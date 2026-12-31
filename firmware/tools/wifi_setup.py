#!/usr/bin/env python3
"""
Yeah Hand - stores the Wi-Fi access in a board with ServoTest, over USB.

Asks for network and password here in the terminal, so they appear in no file and no command line.
Creates a new access token and writes it with the address to dashboard/.env.local (ignored by Git).
The ESP32 only knows 2.4 GHz networks. Unplug 12 V before you plug in USB.

Usage: pip install pyserial, then: python wifi_setup.py --port /dev/ttyACM0
With --current (Linux with NetworkManager) it takes the network this computer is in, with its stored password.
With --hotspot NAME the board opens its own network instead. The computer has to join it and then has
internet only through a cable or a second Wi-Fi adapter.
"""

import argparse
import getpass
import os
import secrets
import subprocess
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


def current_network():
    """Name and stored password of the Wi-Fi this computer uses. The password is not shown."""

    def nmcli(*args):
        return subprocess.run(["nmcli", *args], capture_output=True, text=True, check=True).stdout.rstrip("\n")

    active = [c.rsplit(":", 1) for c in nmcli("-t", "-e", "no", "-f", "UUID,TYPE", "con", "show", "--active").splitlines()]
    uuid = next((u for u, kind in active if kind == "802-11-wireless"), None)
    if not uuid:
        sys.exit("This computer is in no Wi-Fi")
    get = ("-s", "-e", "no", "-g")
    ssid = nmcli(*get, "802-11-wireless.ssid", "con", "show", uuid)
    password = nmcli(*get, "802-11-wireless-security.psk", "con", "show", uuid)
    if not password:
        sys.exit(f'No stored password found for "{ssid}"')
    if input(f'Store the access to "{ssid}" on the board? (y/n) ').strip().lower() != "y":
        sys.exit("Nothing changed")
    return ssid, password


def main():
    ap = argparse.ArgumentParser(description="Store the Wi-Fi access in the board")
    ap.add_argument("--port", required=True, help="USB serial port of the board")
    ap.add_argument("--hotspot", metavar="NAME", help="open an own network with this name")
    ap.add_argument("--current", action="store_true", help="use the network this computer is in")
    args = ap.parse_args()

    if args.current:
        ssid, password = current_network()
    elif args.hotspot:
        ssid = args.hotspot.strip()
        password = getpass.getpass("New password for the hotspot, 8 to 63 characters (stays invisible): ")
        if not 8 <= len(password) <= 63:
            sys.exit("The password must have 8 to 63 characters")
        if getpass.getpass("Again: ") != password:
            sys.exit("The passwords are different")
    else:
        ssid = input("Wi-Fi name (2.4 GHz): ").strip()
        password = getpass.getpass("Wi-Fi password (stays invisible): ")
    if not ssid or "\t" in ssid + password:
        sys.exit("The name is empty or contains a tab")
    token = secrets.token_hex(16)

    with serial.Serial(args.port, 115200, timeout=0.2) as port:
        time.sleep(2)  # opening the port may restart the board
        port.reset_input_buffer()
        port.write(f"{'SPOT' if args.hotspot else 'WIFI'} {ssid}\t{password}\t{token}\n".encode())
        if not wait_for(port, "WIFI stored", 3):
            sys.exit("The board does not answer. Is ServoTest with Wi-Fi on it?")
        print("Stored. Connecting ...", flush=True)
        answer = wait_for(port, "WIFI connected", CONNECT_TIMEOUT_S)

    host = "192.168.4.1" if args.hotspot else "yeahhand.local"
    SETTINGS.unlink(missing_ok=True)
    with open(os.open(SETTINGS, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
        f.write(f"VITE_HAND_HOST={host}\nVITE_HAND_TOKEN={token}\n")
    if not answer:
        sys.exit("No connection. Check name and password and that the network has 2.4 GHz, then start this again.")
    if args.hotspot:
        print(f'Hotspot "{ssid}" is on. Join it with this computer, the board has the address {host}.')
    else:
        print(f"Connected, address {answer.split()[-1]}, name {host}")


if __name__ == "__main__":
    main()
