#!/usr/bin/env python3
"""
Yeah Hand - stores the Wi-Fi access in a board with ServoTest, over USB.

Asks for network and password here in the terminal, so they appear in no file and no command line.
Creates a new access token and writes it with the address to dashboard/.env.local (ignored by Git).
The ESP32 only knows 2.4 GHz networks. Unplug 12 V before you plug in USB.

Usage: pip install pyserial, then: python wifi_setup.py --port /dev/ttyACM0
"""

import argparse
import getpass
import os
import secrets
import sys
import time
from pathlib import Path

import serial  # pyserial

SETTINGS = Path(__file__).resolve().parents[2] / "dashboard" / ".env.local"
CONNECT_TIMEOUT_S = 25


def wait_for(port, start, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        text = port.readline().decode("ascii", errors="replace").strip()
        if text.startswith(start):
            return text
    return ""


def main():
    ap = argparse.ArgumentParser(description="Store the Wi-Fi access in the board")
    ap.add_argument("--port", required=True, help="USB serial port of the board")
    args = ap.parse_args()

    ssid = input("Wi-Fi name (2.4 GHz): ").strip()
    password = getpass.getpass("Wi-Fi password (stays invisible): ")
    if not ssid or "\t" in ssid + password:
        sys.exit("The name is empty or contains a tab")
    token = secrets.token_hex(16)

    with serial.Serial(args.port, 115200, timeout=0.2) as port:
        time.sleep(2)  # opening the port may restart the board
        port.reset_input_buffer()
        port.write(f"WIFI {ssid}\t{password}\t{token}\n".encode())
        if not wait_for(port, "WIFI stored", 3):
            sys.exit("The board does not answer. Is ServoTest with Wi-Fi on it?")
        print("Stored. Connecting ...", flush=True)
        answer = wait_for(port, "WIFI connected", CONNECT_TIMEOUT_S)

    SETTINGS.unlink(missing_ok=True)
    with open(os.open(SETTINGS, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
        f.write(f"VITE_HAND_HOST=yeahhand.local\nVITE_HAND_TOKEN={token}\n")
    if not answer:
        sys.exit("No connection. Check name and password and that the network has 2.4 GHz, then start this again.")
    print(f"Connected, address {answer.split()[-1]}, name yeahhand.local")


if __name__ == "__main__":
    main()
