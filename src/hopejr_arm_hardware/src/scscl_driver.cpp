// scscl_driver.cpp
#include "hopejr_arm_hardware/scscl_driver.hpp"
#include <iostream>

// constructor
SCSCLDriver::SCSCLDriver(const std::string& port)
    : port_(port),
      scs_()
{}

// init
int SCSCLDriver::init() {
    std::cout << "Initializing port connection with scscl servos" << std::endl;

    if (scs_.begin(BAUDRATE, port_.c_str())) {
        std::cout << "Succeeded to open the port connection with scscl servos!" << std::endl;
        return 0;
    } else {
        std::cout << "Failed to open port connection with scscl servos!" << std::endl;
        return -1;
    }
}

//write position in steps
void SCSCLDriver::set_position_step(int id, int scs_pos)
{
    // WritePos(id, position, time, speed)
    // time = 0 forces speed-mode
    // speed = [0, 1000] * steps/s [* 0.005113 rad/s]
    scs_.WritePos(id, scs_pos, 1000, 0);
}


//read postion in steps
int SCSCLDriver::get_position_step(int id)
{
    return (scs_.ReadPos(id));
}


// write position in radians
void SCSCLDriver::set_position_radian(int id, double rad_pos)
{
    double scaled = rad_pos * RAD_TO_SCS_POSITION;     // multiply radians by conversion factor
    int scs_pos = static_cast<int>(scaled + 0.5);      // rounding via +0.5 then cast

    // WritePos(id, position, time, speed)
    // time = 0 forces speed-mode
    // speed = [0, 1000] * steps/s [* 0.005113 rad/s]
    scs_.WritePos(id, scs_pos, 300, 0);
}

// read position in radians
double SCSCLDriver::get_position_radian(int id)
{
    return static_cast<double>(scs_.ReadPos(id)) / RAD_TO_SCS_POSITION;  // divide raw by scale factor
}
