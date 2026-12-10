#include "CommandParser.hpp"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Config.hpp"

namespace {

struct Spec {
    const char* name;
    CmdType     type;
    int         min_args;
    int         max_args;
};

constexpr Spec kSpecs[] = {
    {"PING",   CmdType::Ping,   0, 0},
    {"STATUS", CmdType::Status, 0, 0},
    {"MOVE",   CmdType::Move,   3, 4},
    {"MOVEJ",  CmdType::MoveJ,  3, 3},
    {"JOINT",  CmdType::Joint,  3, 3},
    {"JOG",    CmdType::Jog,    3, 3},
    {"GRIP",   CmdType::Grip,   1, 1},
    {"SPEED",  CmdType::Speed,  1, 1},
    {"HOME",   CmdType::Home,   0, 0},
    {"STOP",   CmdType::Stop,   0, 0},
    {"ESTOP",  CmdType::EStop,  0, 0},
    {"RESET",  CmdType::Reset,  0, 0},
};

void setErr(char* err, size_t len, const char* msg) {
    if (err && len) {
        strncpy(err, msg, len - 1);
        err[len - 1] = '\0';
    }
}

bool iequals(const char* a, const char* b) {
    while (*a && *b) {
        if (toupper(static_cast<unsigned char>(*a)) != toupper(static_cast<unsigned char>(*b)))
            return false;
        ++a; ++b;
    }
    return *a == *b;
}

}  // namespace

const char* CommandParser::name(CmdType t) {
    for (const Spec& s : kSpecs)
        if (s.type == t) return s.name;
    return "?";
}

bool CommandParser::parse(const char* line, Command& out, char* err, size_t err_len) {
    char buf[96];
    if (!line) { setErr(err, err_len, "empty"); return false; }
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char* save = nullptr;
    char* tok = strtok_r(buf, " \t\r\n,", &save);
    if (!tok) { setErr(err, err_len, "empty"); return false; }

    const Spec* spec = nullptr;
    for (const Spec& s : kSpecs) {
        if (iequals(tok, s.name)) { spec = &s; break; }
    }
    if (!spec) { setErr(err, err_len, "unknown command"); return false; }

    Command cmd;
    cmd.type = spec->type;

    while ((tok = strtok_r(nullptr, " \t\r\n,", &save)) != nullptr) {
        if (cmd.argc >= spec->max_args) { setErr(err, err_len, "too many arguments"); return false; }

        // GRIP accepts the keywords OPEN / CLOSE
        if (spec->type == CmdType::Grip && iequals(tok, "OPEN"))  { cmd.a[cmd.argc++] = cfg::GRIP_OPEN;   continue; }
        if (spec->type == CmdType::Grip && iequals(tok, "CLOSE")) { cmd.a[cmd.argc++] = cfg::GRIP_CLOSED; continue; }

        char* end = nullptr;
        const double v = strtod(tok, &end);
        if (end == tok || *end != '\0' || !isfinite(v)) {
            setErr(err, err_len, "bad number");
            return false;
        }
        cmd.a[cmd.argc++] = v;
    }

    if (cmd.argc < spec->min_args) { setErr(err, err_len, "missing arguments"); return false; }

    out = cmd;
    return true;
}
