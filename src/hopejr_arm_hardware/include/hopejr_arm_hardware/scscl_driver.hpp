// scscl_driver.hpp
#ifndef SCSCL_DRIVER_HPP
#define SCSCL_DRIVER_HPP

#include <string>               // std::string
#include "SCServo.h"            // SCSCL class

#define BAUDRATE 1000000        // serial baud rate
#define RAD_TO_SCS_POSITION 195.5696   // steps per radian

class SCSCLDriver {
public:

    SCSCLDriver(const std::string& port);

    int init();                     // open serial port

    void set_position_step(int id, int scs_pos);

    int get_position_step(int id);

    void set_position_radian(int id, double rad_pos);   // write radian command

    double get_position_radian(int id);                 // read radian position

private:
    std::string port_;              // device path
    SCSCL scs_;                     // servo controller
};

#endif