// sms_sts_driver.hpp
#ifndef SMS_STS_DRIVER_HPP      
#define SMS_STS_DRIVER_HPP

#include <string>             
#include "SCServo.h"            

#define BAUDRATE 1000000       
#define TORQUE_ON 1
#define TORQUE_OFF 0

// Conversion factor: servo steps per radian
// (4096 / 360) * (180 / PI) ≈ 651.8986
#define RAD_TO_SMS_STS_POSITION 651.8986

class SMSSTSDriver {
public:                         // Public interface
    SMSSTSDriver(const std::string& port);

    int init();                 // Initialize serial connection

    void set_position_radian(int id, double rad_pos);  // Command servo position in radians

    void set_position_step(int id, int step);

    double get_position_radian(int id);                // Read servo position in radians

    int get_position_step(int id);

    void enable_torque(int id, int enable);

    int get_speed(int id);

private:                        // Internal data
    std::string port_;          // Serial port device path (e.g. "/dev/ttyUSB0")
    SMS_STS sms_sts_;           // Servo controller object from SCServo library
};

#endif // SMS_STS_DRIVER_HPP
