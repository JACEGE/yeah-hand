#!/usr/bin/env python3
"""
Yeah Hand - sends commands over Wi-Fi or the Bluetooth serial port and watches the servos meanwhile.

Prints and logs position, current, load, temperature and voltage. Sends STOP and ends with
exit code 2 when a limit is exceeded, the values stop arriving, or on Ctrl+C.
The fast shut-off is in the firmware (within about 0.1 s); this script is the second line of defence.

Usage:
  pip install pyserial websocket-client
  python hand_monitor.py --list
  python hand_monitor.py --wifi --mode test INFO "+5"                (sketch ServoTest, after wifi_setup.py)
  python hand_monitor.py --port COM7 --mode test INFO "+5"           (ServoTest built for Bluetooth)
  python hand_monitor.py --port COM7 --mode hand --max-ma 500 CALIBRATE  (sketch YeahHandRobot)
  (Windows: the "outgoing" Bluetooth COM port, macOS: /dev/cu.YeahHand..., Linux: /dev/rfcomm0)
Hand mode takes the password from the variable YH_PASSWORD, otherwise from the last line of --register.
Exit codes: 0 done, 1 error or refused command, 2 stopped.
"""

import argparse
import csv
import datetime
import os
import signal
import sys
import time
from pathlib import Path

import serial  # pyserial
from serial.tools import list_ports

MA_PER_UNIT = 6.5
SAMPLES_OVER_LIMIT = 2  # readings in a row
SILENCE_S = 2.0         # no values for this long: stop
TEST_TIMEOUT_S = 120.0
CALIBRATE_TIMEOUT_S = 120.0
# Research commands of YeahHandRobot that move the hand for a long time or change its limits.
BLOCKED_IN_HAND_MODE = ("SWEEP", "KTEST", "CYCLE", "SUPPLY ")
TELEMETRY = {"ROSPOS": "pos", "ROSLOAD": "load", "ROSVOLT": "volt", "ROSTEMP": "temp", "ROSAMPR": "ma"}


WIFI_SETTINGS = Path(__file__).resolve().parents[2] / "dashboard" / ".env.local"  # written by wifi_setup.py


class WifiPort:
    """The WebSocket of the board with the few functions of serial.Serial that are used here."""

    def __init__(self, host, token):
        import websocket  # websocket-client

        self.errors = (websocket.WebSocketException, OSError)
        self.timeout_error = websocket.WebSocketTimeoutException
        self.last_ping = 0.0
        try:
            self.ws = websocket.create_connection(f"ws://{host if ':' in host else host + ':81'}/", timeout=5)
            self.ws.send(f"AUTH {token}")
            if self.ws.recv() != "OK AUTH":
                raise serial.SerialException("the board refused the token, run wifi_setup.py again")
            self.ws.settimeout(0.1)
        except self.errors as e:
            raise serial.SerialException(str(e)) from e

    def write(self, data):
        try:
            self.ws.send(data.decode("ascii").strip())
        except self.errors as e:
            raise serial.SerialException(str(e)) from e

    def readline(self):
        # The board stops a movement without these pings. They are sent here and not by a
        # thread, so that they also end when this script hangs.
        if time.monotonic() - self.last_ping > 0.3:
            self.last_ping = time.monotonic()
            self.write(b"PING")
        try:
            text = self.ws.recv()
        except self.timeout_error:
            return b""
        except self.errors as e:
            raise serial.SerialException(str(e)) from e
        if not text:
            raise serial.SerialException("connection closed")
        return b"" if text == "PONG" or text.startswith("> ") else text.encode() + b"\n"  # "> " repeats a command

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.ws.close()


def open_port(args):
    if not args.wifi:
        return serial.Serial(args.port, 115200, timeout=0.1, write_timeout=2)
    try:
        settings = dict(line.split("=", 1) for line in WIFI_SETTINGS.read_text().splitlines() if "=" in line)
        host, token = settings["VITE_HAND_HOST"], settings["VITE_HAND_TOKEN"]
    except (OSError, KeyError) as e:
        raise serial.SerialException(f"no Wi-Fi settings, run wifi_setup.py first ({e})") from e
    return WifiPort(host, token)


class Stopped(Exception):
    """The movement must stop or was stopped by the firmware."""


class Monitor:
    def __init__(self, port, args, log):
        self.port = port
        self.args = args
        self.log = csv.writer(log)
        self.log_file = log
        self.log.writerow(["time", "servo", "pos", "ma", "load", "temp", "volt", "text"])
        self.values = {}
        self.over = {}
        self.peak_ma = 0
        self.last_values = time.monotonic()
        self.last_print = 0.0
        self.buffer = b""

    def send(self, line):
        self.port.write((line + "\n").encode("ascii"))
        self.port.flush()

    def read_line(self):
        """One complete line, or "" if none arrived within the port timeout."""
        self.buffer += self.port.readline()
        if not self.buffer.endswith(b"\n"):
            return ""
        text = self.buffer.decode("ascii", errors="replace").strip()
        self.buffer = b""
        return text

    def note(self, text):
        print(text, flush=True)
        self.log.writerow([timestamp(), "", "", "", "", "", "", text])
        self.log_file.flush()

    def check(self, servo, pos, ma, load, temp, volt):
        """Logs the values of one servo and compares them with the limits."""
        ma = abs(ma)
        self.last_values = time.monotonic()
        self.peak_ma = max(self.peak_ma, ma)
        self.log.writerow([timestamp(), servo, pos, f"{ma:.0f}", load, temp, f"{volt:.1f}", ""])
        exceeded = ma >= self.args.max_ma or temp >= self.args.max_temp
        self.over[servo] = self.over.get(servo, 0) + 1 if exceeded else 0
        if self.over[servo] >= SAMPLES_OVER_LIMIT:
            raise Stopped(f"servo {servo}: {ma:.0f} mA, {temp} C (limits {self.args.max_ma} mA, {self.args.max_temp} C)")

    def handle(self, text):
        """Takes measured values out of a line. Returns False if the line is something else."""
        key, _, rest = text.partition(" ")
        try:
            if key == "DATA":
                v = dict(part.split("=") for part in rest.split())
                self.check(int(v["id"]), int(v["pos"]), float(v["mA"]), int(v["load"]), int(v["C"]), float(v["V"]))
                self.show(text)
                return True
            if key in TELEMETRY:
                self.values[TELEMETRY[key]] = [int(x) for x in rest.split()]
                if key == "ROSAMPR" and len(self.values) == len(TELEMETRY):  # last line of a block
                    v = self.values
                    self.show("mA " + " ".join(f"{abs(x) * MA_PER_UNIT:.0f}" for x in v["ma"])
                              + " | C " + " ".join(map(str, v["temp"])) + " | closed % " + " ".join(map(str, v["pos"])))
                    for i, row in enumerate(zip(v["pos"], v["ma"], v["load"], v["temp"], v["volt"]), start=1):
                        self.check(i, row[0], row[1] * MA_PER_UNIT, row[2], row[3], row[4] / 10)
                return True
        except (KeyError, ValueError):  # line damaged on the way
            return True
        return False

    def show(self, text):
        if time.monotonic() - self.last_print >= 0.5:
            self.last_print = time.monotonic()
            print("  " + text, flush=True)

    def run(self, command, finished, seconds, timeout_is_error):
        """Sends a command and watches until finished(line) or for the given time. Returns the text lines."""
        self.note(f"> {command.split()[0] if command.startswith('AUTH') else command}")
        self.last_values = time.monotonic()
        self.send(command)
        lines = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            text = self.read_line()
            if text and not self.handle(text):
                self.last_values = time.monotonic()
                if text == "READY":
                    return lines
                self.note(text)
                lines.append(text)
                if text.startswith(("EMERGENCY STOP", "STOPPED", "!!")):
                    raise Stopped("by the firmware")
                if finished(text):
                    return lines
            if time.monotonic() - self.last_values > SILENCE_S:
                raise Stopped("no answer from the board")
        if timeout_is_error:
            raise Stopped("command took too long")
        return lines

    def stop(self):
        """Sends STOP until the board confirms it."""
        for _ in range(3):
            self.send("STOP")
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                text = self.read_line()
                if text and not text.startswith(("DATA", "ROS")):
                    self.note(text)
                    if text.startswith(("EMERGENCY STOP", "STOPPED", "OK, torque off")):
                        return
        self.note("STOP NOT CONFIRMED: PULL THE 12 V PLUG")


def timestamp():
    return datetime.datetime.now().isoformat(timespec="milliseconds")


def password(register):
    if os.environ.get("YH_PASSWORD"):
        return os.environ["YH_PASSWORD"]
    try:
        with open(register, newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))[-1]["password"]
    except (OSError, IndexError, KeyError):
        sys.exit(f"No password: set YH_PASSWORD or give --register (looked for {register})")


def run_test_commands(monitor, commands):
    monitor.run("LOG ON", lambda _: False, TEST_TIMEOUT_S, True)
    for command in commands:
        monitor.run(command, lambda _: False, TEST_TIMEOUT_S, True)
    return 0


def run_hand_commands(monitor, commands, args, secret):
    answer = monitor.run("AUTH " + secret, lambda t: t.startswith(("OK AUTH", "ERR")), SILENCE_S, False)
    if not any(line.startswith("OK AUTH") for line in answer):
        return 1
    monitor.run("TELEMETRY ON", lambda t: t.startswith(("OK", "ERR")), SILENCE_S, True)
    for command in commands:
        if command.upper() == "CALIBRATE":
            lines = monitor.run(command, lambda t: t.startswith(("OK CALIBRATED", "ERR")), CALIBRATE_TIMEOUT_S, True)
            lines += monitor.run("POS", lambda _: False, 1.0, False)
        else:
            lines = monitor.run(command, lambda t: t.startswith("ERR"), args.watch, False)
        if any(line.startswith("ERR") for line in lines):
            return 1
    return 0


def parse_args():
    ap = argparse.ArgumentParser(description="Yeah Hand monitor with automatic STOP")
    ap.add_argument("--list", action="store_true", help="list the serial ports and exit")
    ap.add_argument("--port", help="Bluetooth serial port")
    ap.add_argument("--wifi", action="store_true", help="use Wi-Fi with the settings of wifi_setup.py (ServoTest)")
    ap.add_argument("--mode", choices=["test", "hand"], help="sketch on the board: test = ServoTest, hand = YeahHandRobot")
    ap.add_argument("--max-ma", type=float, default=900, help="current limit of one servo in mA (default 900)")
    ap.add_argument("--max-temp", type=int, default=55, help="temperature limit in C (default 55)")
    ap.add_argument("--watch", type=float, default=5, help="hand mode: seconds to watch after each command (default 5)")
    ap.add_argument("--log", default=f"hand_log_{datetime.date.today()}.csv", help="CSV file, new lines are appended")
    ap.add_argument("--register", default="hands_register.csv", help="CSV register written by provision_hand.py")
    ap.add_argument("commands", nargs="*", help="commands, sent one after the other")
    args = ap.parse_args()
    if not args.list and not ((args.port or args.wifi) and args.mode and args.commands):
        ap.error("--port or --wifi, --mode and at least one command are required")
    if args.mode == "hand":
        for command in args.commands:
            if command.upper().startswith(BLOCKED_IN_HAND_MODE):
                ap.error(f"{command}: not allowed here, it moves the hand for long or changes its limits")
    return args


def main():
    args = parse_args()
    if args.list:
        for p in list_ports.comports():
            print(p.device, "|", p.description, "|", p.hwid)
        return 0
    secret = password(args.register) if args.mode == "hand" else ""

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        port = open_port(args)
    except serial.SerialException as e:
        print(f"Cannot open {args.port or 'Wi-Fi'}: {e}", file=sys.stderr)
        return 1
    with port, open(args.log, "a", newline="", encoding="utf-8") as log:
        monitor = Monitor(port, args, log)
        try:
            time.sleep(1.0)
            port.reset_input_buffer()
            if args.mode == "test":
                code = run_test_commands(monitor, args.commands)
            else:
                code = run_hand_commands(monitor, args.commands, args, secret)
        except (Stopped, KeyboardInterrupt) as e:
            monitor.note(f"STOP: {e or 'interrupted'}")
            code = 2
            try:
                monitor.stop()
            except serial.SerialException:
                monitor.note("LINK LOST: PULL THE 12 V PLUG")
        except serial.SerialException as e:
            monitor.note(f"LINK LOST, PULL THE 12 V PLUG: {e}")
            code = 2
        monitor.note(f"Highest current {monitor.peak_ma:.0f} mA, log in {args.log}")
    return code


if __name__ == "__main__":
    sys.exit(main())
