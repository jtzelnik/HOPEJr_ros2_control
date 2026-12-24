#!/usr/bin/env python3
"""
servo_scan.py - ask every HOPEJr servo "are you there?" and list the silent ones.

READ-ONLY: it sends only PING and READ requests. It never writes to a servo,
so it cannot move the arm, switch torque, or change an ID or calibration.

Stop the ROS launch first: only one program may use the serial line at a time.

    python3 servo_scan.py          check the 23 servos the driver expects
    python3 servo_scan.py --all    also search every other possible ID (0-253)
"""

import os        # open/read/write the serial port as a file
import select    # wait for data to arrive, but give up after a time limit
import sys       # read command-line options, exit with a message
import termios   # Linux serial port settings (speed, raw mode)
import time      # clock used for the time limit
import tty       # helper that switches the port to raw mode

PORT = "/dev/ttyUSB0"   # same port the driver hardcodes
TIMEOUT = 0.05          # seconds to wait for each reply
TRIES = 3               # attempts per servo, so one lost reply isn't called a failure

# ID -> name, copied from hopejr_arm_hardware_interface.cpp
SERVOS = {
    2: "shoulder_pitch", 3: "shoulder_roll", 4: "elbow_yaw", 5: "elbow_pitch",
    6: "wrist_roll", 7: "wrist_pitch", 8: "wrist_yaw",
    10: "thumb_rotation", 11: "thumb_flex_1", 12: "thumb_flex_2", 13: "thumb_flex_3",
    14: "finger1_mcp_left", 15: "finger1_mcp_right", 16: "finger1_flex_2",
    17: "finger2_mcp_left", 18: "finger2_mcp_right", 19: "finger2_flex_2",
    20: "finger3_mcp_left", 21: "finger3_mcp_right", 22: "finger3_flex_2",
    23: "finger4_mcp_left", 24: "finger4_mcp_right", 25: "finger4_flex_2",
}

PING = 0x01             # instruction number: "are you there?"
READ = 0x02             # instruction number: "send me these registers"
FIRST_REG = 56          # position(56-57) speed(58-59) load(60-61) voltage(62) temperature(63)
REG_COUNT = 8           # so 8 bytes covers registers 56 to 63


def open_port():
    """Open the serial port at 1,000,000 baud and return its file number."""
    try:
        # O_RDWR = read and write. O_NOCTTY = don't treat it as a login terminal.
        # O_NONBLOCK = never hang while opening.
        fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as err:
        sys.exit(f"Cannot open {PORT}: {err.strerror}")
    tty.setraw(fd)                          # pass bytes through untouched
    settings = termios.tcgetattr(fd)        # fetch the current settings (a list)
    settings[4] = termios.B1000000          # slot 4 = input speed
    settings[5] = termios.B1000000          # slot 5 = output speed
    settings[2] |= termios.CLOCAL | termios.CREAD   # ignore modem lines, allow receiving
    termios.tcsetattr(fd, termios.TCSANOW, settings)  # apply immediately
    return fd


def ask(fd, servo_id, instruction, params=b""):
    """
    Send one request and return the servo's data bytes.
    Returns None if nothing valid came back.

    Request:  FF FF  ID  LENGTH  INSTRUCTION  PARAMS...  CHECKSUM
    Reply:    FF FF  ID  LENGTH  STATUS       DATA...    CHECKSUM
    """
    body = bytes([servo_id, len(params) + 2, instruction]) + params
    checksum = ~sum(body) & 0xFF            # add the bytes, flip the bits, keep the lowest 8
    termios.tcflush(fd, termios.TCIFLUSH)   # throw away leftovers from an earlier reply
    os.write(fd, b"\xff\xff" + body + bytes([checksum]))

    received = b""
    deadline = time.monotonic() + TIMEOUT
    while (left := deadline - time.monotonic()) > 0:
        if not select.select([fd], [], [], left)[0]:   # wait until bytes arrive or time is up
            break
        try:
            received += os.read(fd, 64)
        except BlockingIOError:                        # woke up but nothing to read yet
            continue
        start = received.find(b"\xff\xff" + bytes([servo_id]))   # find the start of the reply
        if start < 0 or len(received) < start + 4:
            continue                                   # header not complete yet
        end = start + 4 + received[start + 3]          # LENGTH says where the reply ends
        if len(received) < end:
            continue                                   # rest not here yet
        reply = received[start + 2:end]                # everything after FF FF
        if ~sum(reply[:-1]) & 0xFF == reply[-1]:       # does the checksum match?
            return reply[3:-1]                         # drop ID, LENGTH, STATUS and CHECKSUM
        return None                                    # damaged reply
    return None


def check(fd, servo_id):
    """Return (number of pings answered, register bytes or None)."""
    answered = sum(ask(fd, servo_id, PING) is not None for _ in range(TRIES))
    data = None
    if answered:
        for _ in range(TRIES):
            data = ask(fd, servo_id, READ, bytes([FIRST_REG, REG_COUNT]))
            if data is not None and len(data) == REG_COUNT:
                break
            data = None
    return answered, data


def main():
    fd = open_port()
    silent = []
    print(f"{'ID':>3}  {'servo':<18} {'replies':<8} {'position':>8} {'volts':>6} {'temp C':>6}")
    for servo_id, name in SERVOS.items():
        answered, data = check(fd, servo_id)
        if not answered:
            silent.append(servo_id)
            print(f"{servo_id:>3}  {name:<18} {'SILENT':<8}")
            continue
        line = f"{servo_id:>3}  {name:<18} {f'{answered}/{TRIES}':<8}"
        if data:
            # Arm servos (STS) send the low byte first; hand servos (SCS) send the high byte first.
            order = "little" if servo_id <= 8 else "big"
            position = int.from_bytes(data[0:2], order)
            line += f" {position:>8} {data[6] / 10:>6.1f} {data[7]:>6}"   # voltage is in tenths
        print(line)

    if "--all" in sys.argv:
        print("\nSearching every other ID (about 15 seconds)...")
        extra = [i for i in range(254) if i not in SERVOS and ask(fd, i, PING) is not None]
        print("Unexpected IDs that answered:", extra or "none")

    print("\nSilent servos:", silent or "none")
    os.close(fd)


if __name__ == "__main__":
    main()