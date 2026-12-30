// Host-side unit tests (PC, no ESP32). Build & run:
//   cd firmware/test && g++ -std=c++17 -I../RRR_Warehouse test_host.cpp stub_servo.cpp
//     ../RRR_Warehouse/{Kinematics,CommandParser,MotionController,Types}.cpp -o test_host && ./test_host
#include <cstdio>
#include <cmath>
#include "Kinematics.hpp"
#include "CommandParser.hpp"
#include "MotionController.hpp"
#include "Config.hpp"
#include "AgentSearch.hpp"
int fails=0;
#define CHECK(c) do{ if(!(c)){ printf("FAIL %s:%d %s\n",__FILE__,__LINE__,#c); fails++; } }while(0)
int main(){
  JointLimits L{{cfg::J1_MIN,cfg::J2_MIN,cfg::J3_MIN},{cfg::J1_MAX,cfg::J2_MAX,cfg::J3_MAX}};
  Kinematics k(cfg::LINK_D1,cfg::LINK_A2,cfg::LINK_A3,cfg::TOOL_RISE,L);
  int ok=0,tot=0; double maxerr=0; JointAngles r0;
  for(double a=L.min[0];a<=L.max[0];a+=7.5) for(double b=L.min[1];b<=L.max[1];b+=7.5) for(double c=L.min[2];c<=L.max[2];c+=7.5){
    if(b==0 && c==0) continue;   // straight up: on the Z axis, yaw undefined
    JointAngles q{a,b,c}; Vec3 p=k.forward(q); JointAngles r; tot++;
    // try both configs; at least one must roundtrip
    IkResult res=k.inverse(p,r,ElbowConfig::Up);
    if(res!=IkResult::Ok) res=k.inverse(p,r,ElbowConfig::Down);
    if(res==IkResult::Ok){ Vec3 p2=k.forward(r); double e=std::hypot(std::hypot(p.x-p2.x,p.y-p2.y),p.z-p2.z); if(e>maxerr)maxerr=e; ok++; }
  }
  printf("IK roundtrip: %d/%d solved, max pos err %.2e mm\n",ok,tot,maxerr);
  CHECK(maxerr<1e-6); CHECK(ok==tot);
  // block tops (z 20) near the inner edge of the pick area (J2 >= 25 and the 78 mm forearm push it to ~124 mm)
  CHECK(k.inverse({125,0,20},r0)==IkResult::Ok); CHECK(k.inverse({140,0,20},r0)==IkResult::Ok);
  JointAngles r; CHECK(k.inverse({500,0,0},r)==IkResult::OutOfReach);
  CHECK(k.inverse({NAN,0,0},r)==IkResult::Invalid);
  Vec3 home=k.forward({0,30,60}); printf("home = %.2f %.2f %.2f\n",home.x,home.y,home.z);
  CHECK(k.inverse(home,r)==IkResult::Ok && std::fabs(r.j2-30)<1e-6 && std::fabs(r.j3-60)<1e-6);

  // iPhone hotspot 172.20.10.0/28: arm .5, phone .1 -> asks .2 .3 .4 .6 ... .14, then again
  const uint32_t H=172u<<24|20u<<16|10u<<8; int seen=0; uint32_t a=0;
  for(int i=0;i<12;i++){ a=nextAgentAddress(a,H|5,0xFFFFFFF0u,H|1); CHECK(a>H+1 && a<H+15 && a!=H+5); seen|=1<<(a-H); }
  CHECK(seen==0x7FDC); CHECK(nextAgentAddress(a,H|5,0xFFFFFFF0u,H|1)==H+2);
  CHECK(nextAgentAddress(H|2,192u<<24|168u<<16|7,0xFFFFFF00u,192u<<24|168u<<16|1)==(192u<<24|168u<<16|2));  // other network: start over

  Command c; char err[48];
  CHECK(CommandParser::parse("move 100 20 50 30",c,err,48) && c.type==CmdType::Move && c.argc==4 && c.a[1]==20);
  CHECK(CommandParser::parse("GRIP close\n",c,err,48) && c.a[0]==cfg::GRIP_CLOSED);
  CHECK(!CommandParser::parse("MOVE 1 2",c,err,48)); printf("err: %s\n",err);
  CHECK(!CommandParser::parse("MOVE 1 2 x",c,err,48)); printf("err: %s\n",err);
  CHECK(!CommandParser::parse("FLY",c,err,48)); printf("err: %s\n",err);
  CHECK(!CommandParser::parse("HOME 3",c,err,48));
  CHECK(CommandParser::parse("JOG 1,0,-2",c,err,48) && c.a[2]==-2);

  ServoDriver sv; MotionController mc(k,sv); mc.begin();
  // gripper never commanded below GRIP_MIN (closed jaws would stall and burn the servo)
  mc.setGripper(0); CHECK(mc.gripperTarget()==cfg::GRIP_MIN); mc.setGripper(cfg::GRIP_OPEN);
  CHECK(mc.state()==ArmState::Idle);
  Vec3 tgt{160,30,60};
  CmdResult res=mc.moveLinear(tgt,40); printf("move: %s\n",res.msg); CHECK(res.ok);
  uint32_t t=1000; double maxdev=0; Vec3 p0=home;
  while(mc.state()==ArmState::Moving && t<60000){ mc.update(t); t+=20;
    Vec3 p=mc.position(); // distance from line p0->tgt
    double dx=tgt.x-p0.x,dy=tgt.y-p0.y,dz=tgt.z-p0.z,L2=dx*dx+dy*dy+dz*dz;
    double s=((p.x-p0.x)*dx+(p.y-p0.y)*dy+(p.z-p0.z)*dz)/L2;
    double ex=p.x-(p0.x+s*dx),ey=p.y-(p0.y+s*dy),ez=p.z-(p0.z+s*dz);
    maxdev=std::fmax(maxdev,std::sqrt(ex*ex+ey*ey+ez*ez)); }
  Vec3 p=mc.position(); printf("arrived (%.2f %.2f %.2f) in %u ms, line dev %.2e\n",p.x,p.y,p.z,t-1000,maxdev);
  CHECK(mc.state()==ArmState::Idle && std::fabs(p.x-160)<1e-6 && maxdev<1e-6);
  CHECK(!mc.moveLinear({500,0,0}).ok);
  mc.emergencyStop(); CHECK(!mc.jog({1,0,0}).ok); mc.reset(); CHECK(mc.jog({1,0,0}).ok);
  CHECK(!mc.jog({50,0,0}).ok);
  mc.setGripper(cfg::GRIP_CLOSED); for(int i=0;i<100;i++){mc.update(t);t+=20;} CHECK(std::fabs(mc.gripper()-cfg::GRIP_CLOSED)<1e-9);
  CHECK(mc.home().ok);
  printf(fails?"%d FAILURES\n":"ALL PASS\n",fails); return fails;
}
