#!/usr/bin/env python3
"""
servo_table.py - a live table of every servo, read from /dynamic_joint_states.

It only listens. It sends nothing, so it can't move the arm or change a setting.
Press Ctrl+C to quit.

    python3 servo_table.py
"""

import math     # to recognize NaN ("not a number"), which means "not read"
import re       # to split "servo_23_finger4_mcp_left" into 23 and "finger4_mcp_left"
import time

import rclpy                                        # ROS 2 for Python
from control_msgs.msg import DynamicJointState      # the message type on this topic

REFRESH = 0.2       # seconds between redraws, so 5 per second
HOT = 60.0          # degrees C. The servos' factory limit is 70
FAULTS = {1: "voltage", 2: "encoder", 4: "overheating", 8: "overcurrent", 32: "overload"}

latest = None       # the newest message, filled in by on_message
arrived = 0.0       # when it came


def on_message(msg):
    """ROS calls this each time a message arrives."""
    global latest, arrived              # change the variables above, not local copies
    latest = msg
    arrived = time.monotonic()          # a clock that never jumps


def number(value, decimals):
    """Format a number, or show '-' if the driver doesn't read it."""
    return "-" if math.isnan(value) else f"{value:.{decimals}f}"


def fault_words(status):
    """Turn the fault bits into words. '&' checks one bit at a time."""
    return ", ".join(word for bit, word in FAULTS.items() if int(status) & bit)


def draw(msg, age):
    """Print the whole table over the old one."""
    lines = [f"{'ID':>3}  {'servo':<18}{'position':>9}{'load %':>8}{'volts':>7}"
             f"{'temp C':>8}{'amps':>7}{'missed':>8}  notes"]
    # The message has two lists in the same order: names, and each name's values.
    for name, values in zip(msg.joint_names, msg.interface_values):
        match = re.fullmatch(r"servo_(\d+)_(.+)", name)
        if not match:
            continue                    # an ordinary joint, not a servo
        v = dict(zip(values.interface_names, values.values))    # e.g. {"voltage": 11.9, ...}
        notes = []
        if v["online"] == 0:
            notes.append("SILENT, showing last good values")
        if v["status"]:
            notes.append("FAULT: " + (fault_words(v["status"]) or "unknown"))
        if v["temperature"] >= HOT:
            notes.append("HOT")
        lines.append((int(match[1]),
                      f"{match[1]:>3}  {match[2]:<18}{number(v['raw_position'], 0):>9}{number(v['load'], 1):>8}"
                      f"{number(v['voltage'], 1):>7}{number(v['temperature'], 0):>8}{number(v['current'], 2):>7}"
                      f"{number(v['missed_reads'], 0):>8}  {'; '.join(notes)}"))
    rows = [text for _, text in sorted(lines[1:])]              # put them in ID order
    link = "live" if age < 1.0 else f"NO NEW DATA for {age:.0f} s"
    # "\033[H" moves the cursor to the top left, "\033[K" clears to the end of a line,
    # and "\033[J" clears everything below. Redrawing this way avoids flicker.
    print("\033[H" + "\033[K\n".join([lines[0], *rows, "", f"{link}   (Ctrl+C to quit)"]) + "\033[K\033[J",
          end="", flush=True)


def main():
    rclpy.init()                                    # start ROS
    node = rclpy.create_node("servo_table")         # this program's name on the network
    node.create_subscription(DynamicJointState, "/dynamic_joint_states", on_message, 10)
    print("\033[2J\033[HWaiting for /dynamic_joint_states...")   # "\033[2J" clears the screen
    next_draw = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)             # handle a message if one is waiting
            now = time.monotonic()
            if latest and now >= next_draw:
                draw(latest, now - arrived)
                next_draw = now + REFRESH
    except KeyboardInterrupt:                                   # Ctrl+C
        print()


if __name__ == "__main__":
    main()
