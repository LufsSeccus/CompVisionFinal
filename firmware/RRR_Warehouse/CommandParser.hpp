// =============================================================================
//  CommandParser.hpp — text protocol from host (HMI / vision node) to the arm.
//
//  One command per line, '\n' terminated, case-insensitive, space separated:
//
//    PING                      heartbeat (keeps the host watchdog alive)
//    STATUS                    request an immediate telemetry frame
//    MOVE  x y z [speed]       straight-line move of the TCP (mm, mm/s)
//    MOVEJ x y z               joint-interpolated move to a Cartesian target
//    JOINT j1 j2 j3            joint-space move (deg)
//    JOG   dx dy dz            relative straight-line move (mm)
//    GRIP  angle|OPEN|CLOSE    gripper servo angle (deg)
//    SPEED v                   default linear speed (mm/s)
//    HOME                      joint move to the home pose
//    STOP                      controlled stop, hold current position
//    ESTOP                     emergency stop (latched)
//    RESET                     acknowledge fault / release e-stop
//
//  Pure C++: no Arduino dependency, unit-testable on a PC.
// =============================================================================
#ifndef COMMAND_PARSER_HPP
#define COMMAND_PARSER_HPP

#include <stddef.h>

enum class CmdType {
    Ping, Status, Move, MoveJ, Joint, Jog, Grip, Speed, Home, Stop, EStop, Reset
};

struct Command {
    CmdType type = CmdType::Ping;
    double  a[4] = {0, 0, 0, 0};   // numeric arguments
    int     argc = 0;              // number of numeric arguments given
};

class CommandParser {
public:
    // Returns true on success. On failure, a human readable reason is written
    // to err (if err != nullptr).
    static bool parse(const char* line, Command& out, char* err, size_t err_len);

    static const char* name(CmdType t);
};

#endif  // COMMAND_PARSER_HPP
