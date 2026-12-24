#include "hopejr_arm_hardware/hopejr_arm_hardware_interface.hpp"

#include <algorithm>    // std::clamp, std::max
#include <cerrno>       // errno: the system's last error number
#include <cmath>        // std::round, std::lround, std::isfinite
#include <cstring>      // std::strerror: turns errno into words
#include <set>
#include <stdexcept>    // std::runtime_error
#include <unordered_map>

#include "rclcpp/logging.hpp"

namespace  hopejr_arm_hardware {

using Clock = std::chrono::steady_clock;        // a clock that never jumps, used for measuring time
using hardware_interface::CallbackReturn;       // lets us write CallbackReturn without the prefix
using hardware_interface::return_type;

namespace   // private helpers
{
constexpr int STARTUP_TRIES = 5;                                // attempts per servo before giving up at startup
constexpr int GROUP_CHECKS = 6;                                 // times each possible group is tested at startup
constexpr int LIMIT_SLACK = 5;                                  // steps past a limit that are just sensor noise
constexpr auto RETRY_PERIOD = std::chrono::seconds(1);          // how often to try a silent servo again
constexpr auto HAND_REFRESH = std::chrono::milliseconds(1500);  // resend an unchanged hand goal this often

using Params = std::unordered_map<std::string, std::string>;    // setting name -> its text

    // Get a setting as text, or stop with a message that says which one is missing.
std::string text(const Params & params, const std::string & key, const std::string & owner)
{
    const auto found = params.find(key);
    if (found == params.end() || found->second.empty()) {
        throw std::runtime_error(owner + ": setting '" + key + "' is missing");
    }
    return found->second;
}

    // Get a setting as a number.
double number(const Params & params, const std::string & key, const std::string & owner)
{
    const std::string value = text(params, key, owner);
    size_t used = 0;                            // how many characters stod understood
    double result = 0.0;
    try {
        result = std::stod(value, &used);       // "string to double"
    } catch (const std::exception &) {
        used = 0;                               // it couldn't read a number at all
    }
        // stod reads "21x0" as 21. Requiring every character to be used catches typos like that.
    if (used != value.size() || !std::isfinite(result)) {
        throw std::runtime_error(owner + ": setting '" + key + "' is not a number: " + value);
    }
    return result;
}

    // Turn fault bits into words. "&" checks whether one particular bit is set.
std::string describe_status(int status)
{
    std::string words;
    if (status & 1)  words += " voltage";
    if (status & 2)  words += " encoder";
    if (status & 4)  words += " overheating";
    if (status & 8)  words += " overcurrent";
    if (status & 32) words += " overload";
    return words.empty() ? " unknown fault" : words;
}

double round_to(double value, double step)
{
    return step > 0.0 ? std::round(value / step) * step : value;
}
}  // namespace

// ------------------------------------------------------------------ settings

CallbackReturn HOPEJrArmHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
        // The base class stores info in info_ and creates the interfaces listed in the xacro.
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
        return CallbackReturn::ERROR;
    }
    try {
        load_settings();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "Bad settings in hopejr_arm.ros2_control.xacro: %s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void HOPEJrArmHardwareInterface::load_settings()
{
    const Params & hw = info_.hardware_parameters;      // the <param> lines inside <hardware>
    port_ = text(hw, "port", "hardware");
    reply_timeout_ms_ = static_cast<int>(number(hw, "reply_timeout_ms", "hardware"));
    hand_reads_per_cycle_ = static_cast<int>(number(hw, "hand_reads_per_cycle", "hardware"));
    misses_until_offline_ = static_cast<int>(number(hw, "misses_until_offline", "hardware"));
    arm_speed_ = static_cast<int>(number(hw, "arm_speed", "hardware"));
    arm_acceleration_ = static_cast<int>(number(hw, "arm_acceleration", "hardware"));
    hand_move_time_ms_ = static_cast<int>(number(hw, "hand_move_time_ms", "hardware"));

        // The message format has no room for values outside these ranges, and some would be
        // dangerous if they wrapped around: speed 0 means "as fast as possible".
    if (arm_speed_ < 1 || arm_speed_ > 4000) throw std::runtime_error("arm_speed must be 1 to 4000");
    if (arm_acceleration_ < 1 || arm_acceleration_ > 254) throw std::runtime_error("arm_acceleration must be 1 to 254");
    if (hand_move_time_ms_ < 1 || hand_move_time_ms_ > 9999) throw std::runtime_error("hand_move_time_ms must be 1 to 9999");
    if (reply_timeout_ms_ < 1 || reply_timeout_ms_ > 1000) throw std::runtime_error("reply_timeout_ms must be 1 to 1000");
    if (hand_reads_per_cycle_ < 1) throw std::runtime_error("hand_reads_per_cycle must be at least 1");
    if (misses_until_offline_ < 1) throw std::runtime_error("misses_until_offline must be at least 1");

    std::set<std::string> joints;                       // every joint in the xacro
    for (const auto & joint : info_.joints) {
        joints.insert(joint.name);
    }

    servos_.clear();
    std::set<int> ids;                                  // used to catch the same ID appearing twice
    std::set<std::string> joints_with_feedback;
    for (const auto & gpio : info_.gpios) {             // one <gpio> block per servo
        const Params & p = gpio.parameters;
        Servo s;
        s.name = gpio.name;
        s.id = static_cast<int>(number(p, "id", s.name));
        const std::string series = text(p, "series", s.name);
        if (series != "sts" && series != "scs") {
            throw std::runtime_error(s.name + ": series must be sts or scs, not " + series);
        }
            // "condition ? a : b" gives a if the condition is true, otherwise b
        s.series = (series == "sts") ? ServoSeries::STS : ServoSeries::SCS;
        s.joint = text(p, "joint", s.name);
        const std::string feedback = text(p, "feedback", s.name);
        s.feedback = (feedback == "true" || feedback == "True");
        s.neutral = number(p, "neutral", s.name);
        s.steps_per_rad = number(p, "steps_per_rad", s.name);
        s.min_step = static_cast<int>(std::lround(s.neutral + number(p, "min_offset", s.name)));
        s.max_step = static_cast<int>(std::lround(s.neutral + number(p, "max_offset", s.name)));
        s.round_rad = number(p, "round_rad", s.name);

        const int top_step = (s.series == ServoSeries::STS) ? 4095 : 1023;
        if (s.id < 0 || s.id > 253) throw std::runtime_error(s.name + ": id must be 0 to 253");
        if (!ids.insert(s.id).second) throw std::runtime_error(s.name + ": id is used twice");
        if (joints.count(s.joint) == 0) throw std::runtime_error(s.name + ": no joint called " + s.joint);
        if (s.steps_per_rad == 0.0) throw std::runtime_error(s.name + ": steps_per_rad cannot be 0");
        if (s.min_step > s.max_step || s.min_step < 0 || s.max_step > top_step) {
            throw std::runtime_error(s.name + ": neutral plus offsets must stay within 0 to " + std::to_string(top_step));
        }
        if (s.feedback && !joints_with_feedback.insert(s.joint).second) {
            throw std::runtime_error(s.name + ": two servos both have feedback for " + s.joint);
        }
        servos_.push_back(s);
    }
    if (servos_.empty()) {
        throw std::runtime_error("no servos are listed");
    }
    for (const auto & s : servos_) {
        if (joints_with_feedback.count(s.joint) == 0) {
            throw std::runtime_error(s.joint + ": no servo has feedback=true for this joint");
        }
    }
}

// ------------------------------------------------------------------ startup and shutdown

CallbackReturn HOPEJrArmHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
    if (!bus_.open(port_, reply_timeout_ms_)) {
        RCLCPP_ERROR(get_logger(), "Cannot open servo port %s: %s. Is the USB adapter plugged in? "
            "If it has another name, launch with servo_port:=<name>.", port_.c_str(), std::strerror(errno));
        return CallbackReturn::ERROR;
    }

        // Roll call. Check every servo, so that one launch reports all the silent ones.
    int silent = 0;
    for (const auto & servo : servos_) {
        bool answered = false;
        for (int i = 0; i < STARTUP_TRIES && !answered; ++i) {
            answered = bus_.ping(servo.id);
        }
        if (!answered) {
            RCLCPP_ERROR(get_logger(), "Servo %d (%s) is not answering.", servo.id, servo.name.c_str());
            ++silent;
        }
    }
    if (silent > 0) {
        RCLCPP_ERROR(get_logger(), "%d of %zu servos are silent, so the arm will not start. "
            "Check servo power and cables.", silent, servos_.size());
        bus_.close();
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "All %zu servos answered on %s.", servos_.size(), port_.c_str());
    return CallbackReturn::SUCCESS;
}

CallbackReturn HOPEJrArmHardwareInterface::on_cleanup(const rclcpp_lifecycle::State &)
{
    bus_.close();
    return CallbackReturn::SUCCESS;
}

CallbackReturn HOPEJrArmHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
        // Every servo must give a real position before anything is allowed to move.
    for (auto & servo : servos_) {
        std::optional<ServoReading> reading;
        for (int i = 0; i < STARTUP_TRIES && !reading; ++i) {
            reading = bus_.read(servo.id, servo.series);
        }
        if (!reading) {
            RCLCPP_ERROR(get_logger(), "Servo %d (%s) answers, but its position can't be read. Not starting.",
                servo.id, servo.name.c_str());
            return CallbackReturn::ERROR;
        }
        servo.online = true;
        servo.missed_total = 0;
        servo.last_goal = -1;
        servo.last.status = 0;                  // so record() reports any fault that is already present
        record(servo, reading);

        if (servo.last.position < servo.min_step - LIMIT_SLACK || servo.last.position > servo.max_step + LIMIT_SLACK) {
            RCLCPP_WARN(get_logger(), "Servo %d (%s) starts at step %d, outside its range %d to %d. "
                "It will move to the nearest limit.", servo.id, servo.name.c_str(),
                servo.last.position, servo.min_step, servo.max_step);
        }
    }

    find_groups();

        // Set every joint's state, then make the first command "stay where you are".
    for (const auto & joint : info_.joints) {
        set_state(joint.name + "/position", 0.0);       // the wave joints have no servo and stay at 0
    }
    publish_states();
    for (const auto & joint : info_.joints) {
        set_command(joint.name + "/position", get_state(joint.name + "/position"));
    }

        // Time the reading, so you know how high update_rate can go on this computer and adapter.
    double worst_ms = 0.0;
    for (int i = 0; i < 20; ++i) {
        const auto start = Clock::now();
        read_cycle();
        const std::chrono::duration<double, std::milli> took = Clock::now() - start;
        worst_ms = std::max(worst_ms, took.count());
    }
        // Sending goals takes about 2 ms more. Dividing by 2 leaves half of each cycle spare.
        // The suggestion stops at 50 Hz: these servos gain nothing from more.
    const int suggested_hz = std::clamp(static_cast<int>(1000.0 / (worst_ms + 2.0) / 2.0), 1, 50);
    RCLCPP_INFO(get_logger(), "Slowest of 20 read cycles: %.1f ms. Keep update_rate at or below %d Hz.",
        worst_ms, suggested_hz);

    return CallbackReturn::SUCCESS;
}

CallbackReturn HOPEJrArmHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
        // Torque stays on deliberately: switching it off here would drop the arm.
    RCLCPP_WARN(get_logger(), "Driver stopped. The servos are STILL HOLDING. "
        "Support the arm before switching off its power.");
    return CallbackReturn::SUCCESS;
}

// ------------------------------------------------------------------ reading

    // Ask these servos together several times. One bad round is forgiven, two are not.
bool HOPEJrArmHardwareInterface::group_answers(const std::vector<int> & ids)
{
    int bad_rounds = 0;
    for (int i = 0; i < GROUP_CHECKS; ++i) {
        const auto replies = bus_.read_sts_group(ids);
        const bool complete = std::all_of(replies.begin(), replies.end(),
            [](const auto & reply) { return reply.has_value(); });      // true if no reply is missing
        if (!complete && ++bad_rounds > 1) {
            return false;
        }
    }
    return true;
}

    // Asking all arm servos at once would be fastest, but some combinations lose replies.
    // So build the groups by experiment: each servo joins the first group that still answers
    // completely with it added. If none does, it starts a new group.
void HOPEJrArmHardwareInterface::find_groups()
{
    groups_.clear();
    for (size_t i = 0; i < servos_.size(); ++i) {
        if (servos_[i].series != ServoSeries::STS) {
            continue;                               // hand servos are always read one at a time
        }
        bool placed = false;
        for (auto & group : groups_) {
            std::vector<int> ids;
            for (size_t member : group) {
                ids.push_back(servos_[member].id);
            }
            ids.push_back(servos_[i].id);
            if (group_answers(ids)) {
                group.push_back(i);
                placed = true;
                break;                              // leave the inner loop, this servo has a home
            }
        }
        if (!placed) {
            groups_.push_back({i});                 // a new group with only this servo in it
        }
    }

    std::string summary;                            // e.g. "[2 3 4] [5 6 7] [8]"
    for (const auto & group : groups_) {
        summary += " [";
        for (size_t member : group) {
            summary += (member == group.front() ? "" : " ") + std::to_string(servos_[member].id);
        }
        summary += "]";
    }
    RCLCPP_INFO(get_logger(), "Arm servo IDs read together:%s", summary.c_str());
}

return_type HOPEJrArmHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    read_cycle();
    publish_states();
    return return_type::OK;
}

void HOPEJrArmHardwareInterface::read_cycle()
{
        // 1. Every arm servo, every cycle, group by group.
    std::vector<Servo *> ask_directly;          // pointers, so we change the real servos and not copies
    for (const auto & group : groups_) {
        std::vector<Servo *> members;           // the ones that are answering at the moment
        std::vector<int> ids;
        for (size_t index : group) {
            if (servos_[index].online) {
                members.push_back(&servos_[index]);
                ids.push_back(servos_[index].id);
            }
        }
        if (members.size() < 2) {               // a group of one gains nothing
            ask_directly.insert(ask_directly.end(), members.begin(), members.end());
            continue;
        }
        const auto replies = bus_.read_sts_group(ids);
        for (size_t i = 0; i < members.size(); ++i) {
            if (replies[i]) {
                record(*members[i], replies[i]);
            } else {
                ask_directly.push_back(members[i]);     // missing from the group reply: a second chance
            }
        }
    }
    for (Servo * servo : ask_directly) {
        record(*servo, bus_.read(servo->id, servo->series));    // "->" reaches a member through a pointer
    }

    std::vector<Servo *> hand;
    std::vector<Servo *> offline;
    for (auto & servo : servos_) {
        if (!servo.online) {
            offline.push_back(&servo);
        } else if (servo.series == ServoSeries::SCS) {
            hand.push_back(&servo);
        }
    }

        // 2. A few hand servos per cycle, taking turns. They have to be asked one at a time,
        //    and asking all 16 every cycle would slow the arm down.
    const size_t hand_reads = std::min<size_t>(hand_reads_per_cycle_, hand.size());
    for (size_t i = 0; i < hand_reads; ++i) {
        Servo & servo = *hand[next_hand_servo_ % hand.size()];      // % wraps back to the start of the list
        ++next_hand_servo_;
        record(servo, bus_.read(servo.id, servo.series));
    }

        // 3. Once a second, see whether one silent servo has come back.
    if (!offline.empty() && Clock::now() - last_retry_time_ > RETRY_PERIOD) {
        last_retry_time_ = Clock::now();
        Servo & servo = *offline[next_offline_servo_ % offline.size()];
        ++next_offline_servo_;
        record(servo, bus_.read(servo.id, servo.series));
    }
}

void HOPEJrArmHardwareInterface::record(Servo & servo, const std::optional<ServoReading> & reading)
{
    if (!reading) {
            // No answer: keep servo.last, the last good reading, and count the miss.
        ++servo.missed_total;
        ++servo.misses_in_a_row;
        if (servo.online && servo.misses_in_a_row >= misses_until_offline_) {
            servo.online = false;
            RCLCPP_ERROR(get_logger(), "Servo %d (%s) stopped answering. Joint %s will not get new goals "
                "until it is back.", servo.id, servo.name.c_str(), servo.joint.c_str());
        }
        return;
    }

    servo.misses_in_a_row = 0;
    if (!servo.online) {
        servo.online = true;
        servo.last_goal = -1;                   // forces its goal to be sent again
        RCLCPP_WARN(get_logger(), "Servo %d (%s) is answering again.", servo.id, servo.name.c_str());
    }
    if (reading->status != servo.last.status) {     // report a fault once, when it changes
        if (reading->status == 0) {
            RCLCPP_INFO(get_logger(), "Servo %d (%s): fault cleared.", servo.id, servo.name.c_str());
        } else {
            RCLCPP_ERROR(get_logger(), "Servo %d (%s) reports:%s (status %d, %.1f V, %.0f C).",
                servo.id, servo.name.c_str(), describe_status(reading->status).c_str(),
                reading->status, reading->voltage, reading->temperature);
        }
    }
    servo.last = *reading;                      // "*" takes the value out of the optional
}

void HOPEJrArmHardwareInterface::publish_states()
{
    for (const auto & servo : servos_) {
            // the joint angle, for /joint_states and MoveIt
        if (servo.feedback) {
            set_state(servo.joint + "/position", to_radians(servo));
        }
            // the raw values, for /dynamic_joint_states and the GUI
        set_state(servo.name + "/raw_position", static_cast<double>(servo.last.position));
        set_state(servo.name + "/raw_speed", static_cast<double>(servo.last.speed));
        set_state(servo.name + "/load", servo.last.load);
        set_state(servo.name + "/voltage", servo.last.voltage);
        set_state(servo.name + "/temperature", servo.last.temperature);
        set_state(servo.name + "/current", servo.last.current);
        set_state(servo.name + "/status", static_cast<double>(servo.last.status));
        set_state(servo.name + "/online", servo.online ? 1.0 : 0.0);
        set_state(servo.name + "/missed_reads", static_cast<double>(servo.missed_total));
    }
}

// ------------------------------------------------------------------ writing

return_type HOPEJrArmHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
    std::vector<int> arm_ids, arm_goals, hand_ids, hand_goals;
    const auto now = Clock::now();

    for (auto & servo : servos_) {
            // Each knuckle has two servos. If one is silent, moving the other would
            // strain against it, so the whole joint gets no new goals.
        if (!joint_is_healthy(servo.joint)) {
            continue;                                   // skip to the next servo
        }
        const double command = get_command(servo.joint + "/position");
        if (!std::isfinite(command)) {                  // no usable command
            continue;
        }
        const int goal = to_goal_step(servo, command);

        if (servo.series == ServoSeries::STS) {
            arm_ids.push_back(servo.id);
            arm_goals.push_back(goal);
        } else if (goal != servo.last_goal || now - servo.last_goal_time > HAND_REFRESH) {
                // A hand servo restarts its timed move whenever it gets a goal. Repeating an
                // unchanged goal every cycle would keep it from ever finishing.
            hand_ids.push_back(servo.id);
            hand_goals.push_back(goal);
            servo.last_goal_time = now;
        }
        servo.last_goal = goal;
    }
    bus_.write_sts_group(arm_ids, arm_goals, arm_speed_, arm_acceleration_);
    bus_.write_scs_group(hand_ids, hand_goals, hand_move_time_ms_);
    return return_type::OK;
}

bool HOPEJrArmHardwareInterface::joint_is_healthy(const std::string & joint) const
{
    for (const auto & servo : servos_) {
        if (servo.joint == joint && !servo.online) {
            return false;
        }
    }
    return true;
}

double HOPEJrArmHardwareInterface::to_radians(const Servo & servo) const
{
    return round_to((servo.last.position - servo.neutral) / servo.steps_per_rad, servo.round_rad);
}

int HOPEJrArmHardwareInterface::to_goal_step(const Servo & servo, double radians) const
{
        // Clamp BEFORE converting to a whole number, so that a huge command can't overflow.
    const double step = servo.neutral + round_to(radians, servo.round_rad) * servo.steps_per_rad;
    const double safe = std::clamp(step, static_cast<double>(servo.min_step), static_cast<double>(servo.max_step));
    return static_cast<int>(std::lround(safe));         // round to the nearest whole step
}

} // namespace hopejr_arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(hopejr_arm_hardware::HOPEJrArmHardwareInterface, hardware_interface::SystemInterface)
