// servo_bus.cpp
#include "hopejr_arm_hardware/servo_bus.hpp"

#include <poll.h>       // poll(): wait for data, but only for a limited time
#include <sys/ioctl.h>  // ioctl(): special requests to a device

#include <chrono>       // clock for the time limit

namespace   // an unnamed namespace keeps these names private to this file
{
constexpr int BAUD_RATE = 1000000;          // bits per second, set inside every servo

// Register numbers, from Feetech's memory table.
constexpr u8 REG_STS_ACCELERATION = 41;     // STS: acceleration, then goal position, time, speed (7 bytes)
constexpr u8 REG_SCS_GOAL_POSITION = 42;    // SCS: goal position, then time, speed (6 bytes)
constexpr u8 REG_PRESENT_POSITION = 56;     // first of the live-value registers

// How many bytes to read, starting at register 56.
constexpr u8 STS_BYTES = 15;                // 56 to 70, includes current (69 and 70)
constexpr u8 SCS_BYTES = 8;                 // 56 to 63, stops at temperature

constexpr double AMPS_PER_COUNT = 0.0065;   // the current register counts in 6.5 mA steps

// Join two bytes into one number, in the order this servo family uses.
// "<< 8" shifts the high byte up by 8 bits, and "|" merges in the low byte.
int join(const u8 * bytes, ServoSeries series)
{
    if (series == ServoSeries::STS) {
        return (bytes[1] << 8) | bytes[0];
    }
    return (bytes[0] << 8) | bytes[1];
}

// Feetech stores negative numbers as "size plus a direction bit".
// If that bit is set, clear it and make the number negative.
int apply_sign(int value, int direction_bit)
{
    const int mask = 1 << direction_bit;    // a number with only that bit set
    if (value & mask) {
        return -(value & ~mask);
    }
    return value;
}

// Turn the raw bytes into named values. bytes[0] is register 56, bytes[1] is 57, and so on.
ServoReading decode(const u8 * bytes, ServoSeries series, u8 status)
{
    ServoReading r;
    r.position = join(bytes + 0, series);                           // 56, 57
    if (series == ServoSeries::STS) {
        r.position = apply_sign(r.position, 15);
    }
    r.speed = apply_sign(join(bytes + 2, series), 15);              // 58, 59
    r.load = apply_sign(join(bytes + 4, series), 10) / 10.0;        // 60, 61: tenths of a percent
    r.voltage = bytes[6] / 10.0;                                    // 62: tenths of a volt
    r.temperature = bytes[7];                                       // 63
    if (series == ServoSeries::STS) {
        r.current = apply_sign(join(bytes + 13, series), 15) * AMPS_PER_COUNT;   // 69, 70
    }
    r.status = status;      // every reply carries the fault bits, so no extra read is needed
    return r;
}
}  // namespace

// ---------------------------------------------------------------- ServoPort

bool ServoPort::open_port(const std::string & port, int timeout_ms)
{
    close_port();
    IOTimeOut = timeout_ms;                     // library variable: how long to wait for a reply
    if (!begin(BAUD_RATE, port.c_str())) {      // c_str() gives the plain C text that begin() expects
        close_port();
        return false;
    }
    ioctl(fd, TIOCEXCL);    // refuse other programs while we use the port, so two can't talk at once
    return true;
}

void ServoPort::close_port()
{
    if (fd != -1) {         // -1 means "no file open"
        ::close(fd);        // "::" means the system's close(), not a class member
        fd = -1;            // the library's end() does these two in the wrong order and leaks the port
    }
}

int ServoPort::readSCS(unsigned char * data, int length)
{
    return readSCS(data, length, IOTimeOut);
}

// Read up to `length` bytes. Returns how many arrived before the time limit.
int ServoPort::readSCS(unsigned char * data, int length, unsigned long timeout_ms)
{
    using clock = std::chrono::steady_clock;    // a clock that never jumps
    const auto deadline = clock::now() + std::chrono::milliseconds(timeout_ms);
    int received = 0;

    while (received < length) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - clock::now());
        if (left.count() < 0) {
            break;                              // out of time
        }
        pollfd waiter{fd, POLLIN, 0};           // "tell me when fd has data to read"
        if (poll(&waiter, 1, static_cast<int>(left.count()) + 1) <= 0) {
            break;                              // 0 = nothing came, negative = error
        }
        const ssize_t n = ::read(fd, data + received, length - received);
        if (n <= 0) {
            break;                              // the adapter was unplugged
        }
        received += static_cast<int>(n);
    }
    return received;
}

// ---------------------------------------------------------------- ServoBus

bool ServoBus::open(const std::string & port, int timeout_ms)
{
    timeout_ms_ = timeout_ms;
    return port_.open_port(port, timeout_ms);
}

void ServoBus::close()
{
    port_.close_port();
}

bool ServoBus::ping(int id)
{
    return port_.Ping(static_cast<u8>(id)) == id;   // the library returns the ID, or -1
}

std::optional<ServoReading> ServoBus::read(int id, ServoSeries series)
{
    u8 bytes[STS_BYTES] = {};                       // big enough for either family, filled with zeros
    const u8 count = (series == ServoSeries::STS) ? STS_BYTES : SCS_BYTES;

    // Read() checks the ID, length and checksum, and returns 0 if anything is wrong.
    if (port_.Read(static_cast<u8>(id), REG_PRESENT_POSITION, bytes, count) != count) {
        return std::nullopt;                        // "no value"
    }
    return decode(bytes, series, port_.getState());
}

std::vector<std::optional<ServoReading>> ServoBus::read_sts_group(const std::vector<int> & ids)
{
    std::vector<std::optional<ServoReading>> results(ids.size());   // every entry starts empty
    if (ids.empty()) {
        return results;
    }
    std::vector<u8> id_bytes(ids.begin(), ids.end());
    const u8 count = static_cast<u8>(ids.size());

    port_.syncReadBegin(count, STS_BYTES, timeout_ms_);     // make room for all the replies
    port_.syncReadPacketTx(id_bytes.data(), count, REG_PRESENT_POSITION, STS_BYTES);  // ask, then collect
    for (size_t i = 0; i < ids.size(); ++i) {
        u8 bytes[STS_BYTES] = {};
        if (port_.syncReadPacketRx(id_bytes[i], bytes) == STS_BYTES) {   // find this servo's reply
            results[i] = decode(bytes, ServoSeries::STS, port_.getState());
        }
    }
    port_.syncReadEnd();                                    // free that room
    return results;
}

void ServoBus::write_sts_group(
    const std::vector<int> & ids, const std::vector<int> & goals, int speed, int acceleration)
{
    if (ids.empty()) {
        return;
    }
    std::vector<u8> id_bytes(ids.begin(), ids.end());
    std::vector<u8> data;
    for (int goal : goals) {
        // "& 0xFF" keeps the low byte, ">> 8" gives the high byte. STS wants the low byte first.
        const u8 packet[7] = {
            static_cast<u8>(acceleration),
            static_cast<u8>(goal & 0xFF), static_cast<u8>(goal >> 8),
            0, 0,                                           // time: unused in this mode
            static_cast<u8>(speed & 0xFF), static_cast<u8>(speed >> 8)};
        data.insert(data.end(), packet, packet + 7);        // add these 7 bytes to the end
    }
    port_.syncWrite(id_bytes.data(), static_cast<u8>(ids.size()), REG_STS_ACCELERATION, data.data(), 7);
}

void ServoBus::write_scs_group(
    const std::vector<int> & ids, const std::vector<int> & goals, int move_time_ms)
{
    if (ids.empty()) {
        return;
    }
    std::vector<u8> id_bytes(ids.begin(), ids.end());
    std::vector<u8> data;
    for (int goal : goals) {
        const u8 packet[6] = {                              // SCS wants the high byte first
            static_cast<u8>(goal >> 8), static_cast<u8>(goal & 0xFF),
            static_cast<u8>(move_time_ms >> 8), static_cast<u8>(move_time_ms & 0xFF),
            0, 0};                                          // speed 0: the move time decides the speed
        data.insert(data.end(), packet, packet + 6);
    }
    port_.syncWrite(id_bytes.data(), static_cast<u8>(ids.size()), REG_SCS_GOAL_POSITION, data.data(), 6);
}
