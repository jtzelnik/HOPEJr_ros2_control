// sts_sms_driver.cpp
#include "hopejr_arm_hardware/sms_sts_driver.hpp"   // Include this class's declaration
#include <iostream>             // std::cout, std::endl

SMSSTSDriver::SMSSTSDriver(const std::string& port)
    : port_(port),             // Member initializer: copy ctor argument into port_
      sms_sts_()               // Default-construct SMS_STS object
{}

int SMSSTSDriver::init() {
    std::cout << "Initializing port connection with sms/sts servos" << std::endl;

    // Open port at BAUDRATE using the underlying SMS_STS object.
    // begin(...) returns non-zero on success (per SCServo convention).
    if (sms_sts_.begin(BAUDRATE, port_.c_str())) {
        std::cout << "Succeeded to open the port connection with sms/sts servos!" << std::endl;
        return 0;              // 0 used here as success code
    } else {
        std::cout << "Failed to open port connection with sms/sts servos!" << std::endl;
        return -1;             // -1 used here as failure code
    }
}

void SMSSTSDriver::set_position_radian(int id, double rad_pos)
{
    // Convert radians to internal position units
    double scaled = rad_pos * RAD_TO_SMS_STS_POSITION;

    // static_cast<int> — C++ cast to int
    // + 0.5 to round to nearest integer
    int sts_sms_pos = static_cast<int>(scaled + 0.5);

    // WritePos(ID, position, speed, acceleration)
    // speed
        // 0 => maximum speed (library-specific behavior)
        // [1, 254] => * 0.0146 RPM [* 0.001529 rad/s]
    // acceleration 
        // 0 => maximum acceleration
        // [1, 254] => * 8.7 degrees/s^2 [* 0.152 rad/s^2]
    sms_sts_.WritePosEx(id, sts_sms_pos, 0, 128);
}

void SMSSTSDriver::set_position_step(int id, int step)
{
    sms_sts_.WritePosEx(id, step, 256, 2);
}

double SMSSTSDriver::get_position_radian(int id)
{
    // ReadPos(id) returns position in internal units.
    // Convert back to radians by dividing by the same scale factor.
    return static_cast<double>(sms_sts_.ReadPos(id)) / RAD_TO_SMS_STS_POSITION;
}

int SMSSTSDriver::get_position_step(int id)
{
    return sms_sts_.ReadPos(id);
}

void SMSSTSDriver::enable_torque(int id, int enable)
{
    sms_sts_.EnableTorque(id, enable);
}


//bit 15 indicates direction
// return int * 0.0146 RPM
int SMSSTSDriver::get_speed(int id)
{
    return sms_sts_.ReadSpeed(id);
}