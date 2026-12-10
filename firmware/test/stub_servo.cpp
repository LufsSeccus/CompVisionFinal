// Stub ServoDriver for host tests: records angles instead of driving LEDC.
#include "ServoDriver.hpp"
void ServoDriver::begin(){}
double ServoDriver::jointToServo(Channel, double d){return d;}
void ServoDriver::writeServoDeg(Channel ch,double d){servo_deg_[ch]=d;}
void ServoDriver::writeJoints(const JointAngles& q){servo_deg_[0]=q.j1;servo_deg_[1]=q.j2;servo_deg_[2]=q.j3;}
void ServoDriver::writeGripper(double d){servo_deg_[3]=d;}
