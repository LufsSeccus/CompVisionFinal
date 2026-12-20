#include "RosInterface.hpp"

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/point.h>
#include <geometry_msgs/msg/point_stamped.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/string.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "AgentSearch.hpp"
#include "Config.hpp"
#include "Telemetry.hpp"
#include "WifiService.hpp"

// All micro-ROS objects live in this translation unit and are touched only by
// the ROS task.
namespace {

constexpr double kDeg2Rad = M_PI / 180.0;

Mailbox* g_mb = nullptr;
micro_ros_agent_locator g_locator;

rcl_allocator_t   g_alloc;
rclc_support_t    g_support;
rcl_node_t        g_node;
rclc_executor_t   g_exec;
rcl_publisher_t   g_pub_joints, g_pub_tcp, g_pub_status, g_pub_result;
rcl_subscription_t g_sub_cmd, g_sub_goal;

// ---- message storage (static, no heap in the hot path) ----
sensor_msgs__msg__JointState   g_joints_msg;
geometry_msgs__msg__PointStamped g_tcp_msg;
std_msgs__msg__String          g_status_msg, g_result_msg, g_cmd_msg;
geometry_msgs__msg__Point      g_goal_msg;

char   g_frame_buf[16];
char   g_status_buf[384];
char   g_result_buf[Mailbox::kLineLen * 2];
char   g_cmd_buf[Mailbox::kLineLen];
rosidl_runtime_c__String g_joint_names[4];
char   g_name_bufs[4][8] = {"j1", "j2", "j3", "gripper"};
double g_joint_pos[4];

bool g_time_synced = false;
bool g_search = false;            // AGENT_IP "auto"
uint32_t g_last_rx = 0;           // last message from the PC (the HMI sends PING twice a second)

// Longest ping / receive / publish in the last second (ms), sent along in /status as "ms".
struct Timing { uint32_t ping = 0, spin = 0, publish = 0; };
Timing   g_worst, g_shown;
uint32_t g_timing_since = 0;

void keepMax(uint32_t& worst, uint32_t started) {
    const uint32_t ms = millis() - started;
    if (ms > worst) worst = ms;
}

uint32_t toNumber(const IPAddress& ip) {
    return (uint32_t)ip[0] << 24 | (uint32_t)ip[1] << 16 | (uint32_t)ip[2] << 8 | ip[3];
}

IPAddress toAddress(uint32_t n) { return IPAddress(n >> 24, n >> 16, n >> 8, n); }

// One question to the agent; when searching, each silence moves on to the next address.
// The transport reads g_locator.address for every packet, and only this task uses it.
bool findAgent() {
    if (g_search && toNumber(g_locator.address) == 0) {
        const uint32_t a = nextAgentAddress(0, toNumber(WiFi.localIP()), toNumber(WiFi.subnetMask()),
                                            toNumber(WiFi.gatewayIP()));
        if (!a) return false;
        g_locator.address = toAddress(a);
    }
    if (rmw_uros_ping_agent(g_search ? cfg::AGENT_SEARCH_WAIT_MS : 100, 1) == RMW_RET_OK) {
        if (g_search) Serial.printf("[ROS] found the agent at %s\n", g_locator.address.toString().c_str());
        return true;
    }
    if (g_search)
        g_locator.address = toAddress(nextAgentAddress(
            toNumber(g_locator.address), toNumber(WiFi.localIP()), toNumber(WiFi.subnetMask()),
            toNumber(WiFi.gatewayIP())));
    return false;
}

// Best-effort calls: a failed publish/fini is not actionable here.
inline void ignore(rcl_ret_t) {}

enum class AgentState { Waiting, Available, Connected, Disconnected };

void setString(rosidl_runtime_c__String& s, char* buf, size_t cap) {
    s.data = buf;
    s.size = strlen(buf);
    s.capacity = cap;
}

void initMessages() {
    strncpy(g_frame_buf, cfg::ROS_BASE_FRAME, sizeof(g_frame_buf) - 1);

    for (int i = 0; i < 4; ++i) setString(g_joint_names[i], g_name_bufs[i], sizeof(g_name_bufs[i]));
    g_joints_msg.name.data = g_joint_names;
    g_joints_msg.name.size = g_joints_msg.name.capacity = 4;
    g_joints_msg.position.data = g_joint_pos;
    g_joints_msg.position.size = g_joints_msg.position.capacity = 4;
    g_joints_msg.velocity.size = g_joints_msg.effort.size = 0;
    setString(g_joints_msg.header.frame_id, g_frame_buf, sizeof(g_frame_buf));
    setString(g_tcp_msg.header.frame_id, g_frame_buf, sizeof(g_frame_buf));

    g_status_buf[0] = g_result_buf[0] = g_cmd_buf[0] = '\0';
    setString(g_status_msg.data, g_status_buf, sizeof(g_status_buf));
    setString(g_result_msg.data, g_result_buf, sizeof(g_result_buf));
    setString(g_cmd_msg.data, g_cmd_buf, sizeof(g_cmd_buf));
}

void stamp(builtin_interfaces__msg__Time& t) {
    int64_t ns = g_time_synced ? rmw_uros_epoch_nanos() : (int64_t)millis() * 1000000LL;
    t.sec = (int32_t)(ns / 1000000000LL);
    t.nanosec = (uint32_t)(ns % 1000000000LL);
}

// ---- subscription callbacks: only forward into the mailbox ----
void onCommand(const void* msgin) {
    const auto* m = static_cast<const std_msgs__msg__String*>(msgin);
    g_last_rx = millis();
    if (m->data.data && m->data.size) g_mb->pushCommand(m->data.data);
}

void onGoal(const void* msgin) {
    const auto* m = static_cast<const geometry_msgs__msg__Point*>(msgin);
    g_last_rx = millis();
    char line[Mailbox::kLineLen];
    snprintf(line, sizeof(line), "MOVE %.2f %.2f %.2f", m->x * 1000.0, m->y * 1000.0, m->z * 1000.0);
    g_mb->pushCommand(line);
}

#define RC(fn) do { if ((fn) != RCL_RET_OK) { Serial.printf("[ROS] %s failed\n", #fn); return false; } } while (0)

bool createEntities() {
    g_alloc = rcl_get_default_allocator();

    // start from empty handles, so destroyEntities() is safe after a partly failed attempt
    memset(&g_support, 0, sizeof(g_support));
    g_node = rcl_get_zero_initialized_node();
    g_exec = rclc_executor_get_zero_initialized_executor();
    g_pub_joints = g_pub_tcp = g_pub_status = g_pub_result = rcl_get_zero_initialized_publisher();
    g_sub_cmd = g_sub_goal = rcl_get_zero_initialized_subscription();

    // The library has only 3 slots for these options and the support object keeps its own copy:
    // give ours back every time, or the third reconnect and all later ones fail.
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    RC(rcl_init_options_init(&opts, g_alloc));
    rcl_ret_t started = rcl_init_options_set_domain_id(&opts, cfg::ROS_DOMAIN_ID);
    if (started == RCL_RET_OK)
        started = rclc_support_init_with_options(&g_support, 0, nullptr, &opts, &g_alloc);
    ignore(rcl_init_options_fini(&opts));
    RC(started);
    RC(rclc_node_init_default(&g_node, cfg::ROS_NODE_NAME, cfg::ROS_NAMESPACE, &g_support));

    RC(rclc_publisher_init_best_effort(&g_pub_joints, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states"));
    RC(rclc_publisher_init_best_effort(&g_pub_tcp, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, PointStamped), "tcp_pose"));
    RC(rclc_publisher_init_best_effort(&g_pub_status, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "status"));
    RC(rclc_publisher_init_default(&g_pub_result, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "command_result"));

    RC(rclc_subscription_init_default(&g_sub_cmd, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "command"));
    RC(rclc_subscription_init_default(&g_sub_goal, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Point), "goal_pose"));

    RC(rclc_executor_init(&g_exec, &g_support.context, 2, &g_alloc));
    RC(rclc_executor_add_subscription(&g_exec, &g_sub_cmd, &g_cmd_msg, &onCommand, ON_NEW_DATA));
    RC(rclc_executor_add_subscription(&g_exec, &g_sub_goal, &g_goal_msg, &onGoal, ON_NEW_DATA));

    g_time_synced = rmw_uros_sync_session(500) == RMW_RET_OK;
    Serial.printf("[ROS] connected as /%s/%s (time sync %s)\n", cfg::ROS_NAMESPACE,
                  cfg::ROS_NODE_NAME, g_time_synced ? "ok" : "failed");
    return true;
}

void destroyEntities() {
    rmw_context_t* ctx = rcl_context_get_rmw_context(&g_support.context);
    if (ctx) (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);

    ignore(rcl_subscription_fini(&g_sub_cmd, &g_node));
    ignore(rcl_subscription_fini(&g_sub_goal, &g_node));
    ignore(rcl_publisher_fini(&g_pub_joints, &g_node));
    ignore(rcl_publisher_fini(&g_pub_tcp, &g_node));
    ignore(rcl_publisher_fini(&g_pub_status, &g_node));
    ignore(rcl_publisher_fini(&g_pub_result, &g_node));
    ignore(rclc_executor_fini(&g_exec));
    ignore(rcl_node_fini(&g_node));
    ignore(rclc_support_fini(&g_support));
    g_time_synced = false;
}

void publishTelemetry() {
    const ArmSnapshot s = g_mb->readSnapshot();

    stamp(g_joints_msg.header.stamp);
    g_joint_pos[0] = s.q.j1 * kDeg2Rad;
    g_joint_pos[1] = s.q.j2 * kDeg2Rad;
    g_joint_pos[2] = s.q.j3 * kDeg2Rad;
    g_joint_pos[3] = s.grip * kDeg2Rad;
    ignore(rcl_publish(&g_pub_joints, &g_joints_msg, nullptr));

    g_tcp_msg.header.stamp = g_joints_msg.header.stamp;
    g_tcp_msg.point.x = s.pos.x / 1000.0;
    g_tcp_msg.point.y = s.pos.y / 1000.0;
    g_tcp_msg.point.z = s.pos.z / 1000.0;
    ignore(rcl_publish(&g_pub_tcp, &g_tcp_msg, nullptr));

    telemetry::buildStatus(g_status_buf, sizeof(g_status_buf), s);
    size_t len = strlen(g_status_buf);
    if (len > 1 && g_status_buf[len - 1] == '}' && len + 40 < sizeof(g_status_buf))
        len += snprintf(g_status_buf + len - 1, 40, ",\"ms\":[%u,%u,%u]}", (unsigned)g_shown.ping,
                        (unsigned)g_shown.spin, (unsigned)g_shown.publish) - 1;
    g_status_msg.data.size = len;
    ignore(rcl_publish(&g_pub_status, &g_status_msg, nullptr));
}

void publishAcks() {
    while (g_mb->popAck(g_result_buf)) {
        g_result_msg.data.size = strlen(g_result_buf);
        ignore(rcl_publish(&g_pub_result, &g_result_msg, nullptr));
    }
}

}  // namespace

void RosInterface::begin(Mailbox& mailbox, const char* agent_ip, uint16_t agent_port) {
    g_mb = &mailbox;
    initMessages();

    g_search = strcmp(agent_ip, "auto") == 0;
    if (!g_search) g_locator.address.fromString(agent_ip);
    g_locator.port = agent_port;
    rmw_uros_set_custom_transport(false, &g_locator,
                                  arduino_wifi_transport_open, arduino_wifi_transport_close,
                                  arduino_wifi_transport_write, arduino_wifi_transport_read);

    Serial.printf("[ROS] agent udp4 %s:%u, domain %u\n", agent_ip, agent_port,
                  (unsigned)cfg::ROS_DOMAIN_ID);
    xTaskCreatePinnedToCore(&RosInterface::taskEntry, "ros", cfg::ROS_TASK_STACK, this,
                            cfg::ROS_TASK_PRIORITY, nullptr, cfg::ROS_TASK_CORE);
}

void RosInterface::taskEntry(void* arg) {
    static_cast<RosInterface*>(arg)->run();
}

void RosInterface::run() {
    AgentState st = AgentState::Waiting;
    uint32_t last_ping = 0, last_pub = 0;

    for (;;) {
        if (paused_) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        const uint32_t now = millis();
        switch (st) {
            case AgentState::Waiting:
                if (now - last_ping >= (g_search ? cfg::AGENT_SEARCH_WAIT_MS : cfg::AGENT_RETRY_MS)) {
                    last_ping = now;
                    if (WifiService::linkUp() && findAgent())
                        st = AgentState::Available;
                }
                break;

            case AgentState::Available:
                if (createEntities()) {
                    st = AgentState::Connected;
                    g_last_rx = last_ping = millis();
                    g_mb->setAgentConnected(true);
                } else {
                    destroyEntities();
                    st = AgentState::Waiting;
                }
                break;

            case AgentState::Connected:
                // a message from the PC proves the link just as well as a ping
                if (now - last_ping >= cfg::AGENT_PING_PERIOD_MS && now - g_last_rx >= cfg::AGENT_QUIET_MS) {
                    const bool alive = rmw_uros_ping_agent(100, 3) == RMW_RET_OK;
                    keepMax(g_worst.ping, now);
                    last_ping = millis();
                    if (!alive) {
                        st = AgentState::Disconnected;
                        break;
                    }
                }
                {
                    const uint32_t t = millis();
                    rclc_executor_spin_some(&g_exec, RCL_MS_TO_NS(1));
                    keepMax(g_worst.spin, t);
                }
                if (millis() - last_pub >= cfg::ROS_PUBLISH_PERIOD_MS) {
                    last_pub = millis();
                    publishTelemetry();
                    keepMax(g_worst.publish, last_pub);
                }
                publishAcks();
                if (millis() - g_timing_since >= 1000) {
                    g_timing_since = millis();
                    g_shown = g_worst;
                    g_worst = Timing();
                    if (g_shown.ping + g_shown.spin + g_shown.publish > 300)
                        Serial.printf("[ROS] slow: ping %u, receive %u, publish %u ms\n", (unsigned)g_shown.ping,
                                      (unsigned)g_shown.spin, (unsigned)g_shown.publish);
                }
                break;

            case AgentState::Disconnected:
                Serial.println("[ROS] agent lost");
                g_mb->setAgentConnected(false);
                destroyEntities();
                st = AgentState::Waiting;
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}
