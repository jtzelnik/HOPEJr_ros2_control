#ifndef HOPEJR_SERVO_BUS_HPP
#define HOPEJR_SERVO_BUS_HPP

// servo_bus.hpp
//
// Everything that talks to the servos over the USB serial adapter lives here.
// It knows about IDs, registers and bytes. It knows nothing about ROS, joints or radians.
//
// It replaces scscl_driver and sms_sts_driver, which each opened the same port separately.

#include <limits>       // std::numeric_limits, used for "not a number"
#include <optional>     // std::optional: a value that may be missing
#include <string>       // std::string
#include <vector>       // std::vector

#include "SCServo.h"    // Feetech library: SCSerial builds and checks the messages

// The two servo families on the arm. They use the same message format,
// but send two-byte numbers in opposite byte orders.
enum class ServoSeries
{
    STS,    // arm:  low byte first,  0 to 4095 steps
    SCS     // hand: high byte first, 0 to 1023 steps
};

// One set of live values from one servo.
struct ServoReading
{
    int position = 0;           // steps
    int speed = 0;              // raw register value, about steps per second. The sign is the direction
    double load = 0.0;          // percent of full motor drive. This is NOT measured torque
    double voltage = 0.0;       // volts at the servo
    double temperature = 0.0;   // degrees Celsius
    double current = std::numeric_limits<double>::quiet_NaN();  // amps. NaN ("not a number") = not read
    int status = 0;             // fault bits: 1 voltage, 2 encoder, 4 overheating, 8 overcurrent, 32 overload
};

// Small addition to Feetech's SCSerial class.
// ": public SCSerial" means ServoPort has everything SCSerial has, plus the changes below.
class ServoPort : public SCSerial
{
public:
    ~ServoPort() { close_port(); }      // runs automatically when the object is destroyed
    bool open_port(const std::string & port, int timeout_ms);
    void close_port();

protected:
    // Replacements for the library's read functions. The originals loop forever
    // if the USB cable is pulled out, because they never check for a read error.
    int readSCS(unsigned char * data, int length) override;
    int readSCS(unsigned char * data, int length, unsigned long timeout_ms) override;
};

class ServoBus
{
public:
    // Open the port. Returns false if it could not be opened.
    bool open(const std::string & port, int timeout_ms);
    void close();

    // Ask one servo "are you there?"
    bool ping(int id);

    // Read one servo. Returns an empty optional if there was no valid reply,
    // so a missing answer can never be mistaken for a position.
    std::optional<ServoReading> read(int id, ServoSeries series);

    // Read several STS servos with ONE request. The result has one entry per ID, in the same order.
    std::vector<std::optional<ServoReading>> read_sts_group(const std::vector<int> & ids);

    // Send goals to several servos with ONE message. Servos do not reply to these.
    void write_sts_group(const std::vector<int> & ids, const std::vector<int> & goals, int speed, int acceleration);
    void write_scs_group(const std::vector<int> & ids, const std::vector<int> & goals, int move_time_ms);

private:
    ServoPort port_;
    int timeout_ms_ = 30;
};

#endif // HOPEJR_SERVO_BUS_HPP
