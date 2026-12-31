# Bring-up with Claude Code

Instructions for Claude Code on the computer of the person who builds the six-servo hand. It flashes the
board, tests the servos one by one and brings the hand into operation. Talk to the person in their own language,
in short steps, one at a time.

## Rules

1. **Ask before every movement.** Name the servo, the direction and the angle, then wait for a clear yes.
   One yes is valid for one command. Do not use a permission mode that runs commands without asking.
2. **One servo per step** until all of them have passed.
3. The person keeps one hand on the 12 V plug during every movement and keeps fingers away from the hand.
   Pulling the plug is the only emergency stop that always works.
4. **USB and 12 V are never connected at the same time.** Flash over USB with 12 V unplugged. Test over Wi-Fi or
   Bluetooth with USB unplugged. At every change, say what to unplug and what to plug in, and wait for the confirmation.
5. Send commands to a powered board only with `tools/hand_monitor.py`, never with a serial terminal or a script
   of your own. The person can also use the dashboard (`dashboard/README.md`).
6. Exit code 2 means that something stopped the movement. Do not repeat the command. Show the last lines of the
   log, find the cause together, continue only after the person agrees.
7. Do not raise `--max-ma`, `FORCE` or any limit in the firmware to get past a stop.
8. The password of the hand never goes into Git, a commit, an issue or a message.

What protects the hand: the firmware checks current and load itself and switches the torque off. ServoTest stops
at 500 mA, when the servo is blocked and when the link is lost. YeahHandRobot switches off all servos after
about 60 ms at 975 mA or load 600 and stays off until `RESET`. The script is the second line: it logs everything
and sends `STOP` at its own limits, when values stop arriving, and on Ctrl+C. You are too slow to be a protection.
YeahHandRobot does **not** stop when the link is lost: it holds its position.

## Step 1: Identify the board

Ask for the text printed on the board. Do not go on with a guess.

| | Servo Driver with ESP32 | Bus Servo Driver HAT (A) |
|---|---|---|
| USB-C | one | two: use **ESP32-USB**, not "Bus Servo" |
| Slide switch | none | must be on **ESP32** |
| FQBN | `esp32:esp32:esp32da` | `esp32:esp32:esp32` |
| USB chip | see the device list | CH343 |
| 12 V barrel plug | 5.5 x 2.1 mm | 5.5 x 2.5 mm |

Both use GPIO 18 and 19 for the servos, so the sketches need no change. The servo goes into one of the two
three-pin sockets marked D V G. The four-pin RS485 socket is not for these servos. The supply must be 12 V DC;
on the green terminal V is plus and G is minus. EN restarts the board. BOOT is only needed if the upload does not
start: hold BOOT, press EN once, release BOOT.

## Step 2: Prepare the computer

Detect the operating system. Inside WSL, use the tools of Windows itself: WSL sees neither USB nor Bluetooth ports.

1. Install arduino-cli: Windows `winget install ArduinoSA.CLI`, macOS `brew install arduino-cli`, Linux see
   <https://arduino.github.io/arduino-cli/latest/installation/>.
2. Install the ESP32 package, version 3.3.12. Version 4 has no BluetoothSerial by default.

       arduino-cli config init
       arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
       arduino-cli core update-index
       arduino-cli core install esp32:esp32@3.3.12
       arduino-cli lib install SCServo@1.0.2 WebSockets@2.7.2

3. `python -m pip install pyserial websocket-client` (use a virtual environment if pip refuses).
4. Compile both sketches before anything is plugged in. Run this in the folder `firmware`:

       arduino-cli compile --fqbn <FQBN> src/ServoTest
       arduino-cli compile --fqbn <FQBN> src/YeahHandRobot

## Step 3: Flash ServoTest

1. Confirm: 12 V unplugged, no servo connected. Then plug in USB.
2. Find the port with `python tools/hand_monitor.py --list`. If none appears, try another cable (many only charge),
   then the driver of the USB chip.
3. `arduino-cli upload --fqbn <FQBN> -p <USB port> src/ServoTest`. On Linux the user must be in the group `dialout`.
4. The person runs `python tools/wifi_setup.py --port <USB port>` in their own terminal and types the Wi-Fi password
   there. Never ask for the password in the chat. The ESP32 only knows 2.4 GHz.
5. Confirm: USB unplugged.

## Step 4: Connect

1. With USB unplugged, the person connects one servo and then 12 V.
2. `python tools/hand_monitor.py --wifi --mode test INFO` must show one servo at about 12 V.

Without Wi-Fi, compile ServoTest with `--build-property compiler.cpp.extra_flags=-DREMOTE_BLUETOOTH`, pair with
`YeahHand-Test` and use `--port <BT port>` instead of `--wifi`. YeahHandRobot (step 6) always uses Bluetooth. The port is:

- Windows: Bluetooth settings, "More Bluetooth options", tab "COM Ports", the **outgoing** port.
- macOS: `/dev/cu.YeahHand-Test`
- Linux: `bluetoothctl` to pair, then `sudo rfcomm bind 0 <MAC> 1`, port `/dev/rfcomm0`

## Step 5: Test each servo

Only one servo is connected. Spool and tendon are off, because ServoTest does not know the limits of a finger.
Unplug 12 V before you change the servo. Every call is a movement of its own that needs a yes:

1. `INFO`, then `CENTER` (does not move; the present position becomes the middle).
2. `+5`, `-5`, then `+` and `-` (10 degrees). Ask whether the disc turned freely and without noise.
3. `SWEEP 30`, then `SWEEP 120` if nothing is in the way.
4. If the horn has to point elsewhere: move there in small steps, then `CENTER` again.
5. `ID <n>`: 1 index, 2 middle, 3 ring, 4 thumb flexion, 5 thumb rotation, 6 little finger. Label the servo.

With several motors connected: `SCAN` lists them, `SERVO <n>` chooses the one that moves, `STOP` switches off all.
A missing ID can mean a loose cable or two motors with the same ID. `ID` only works with one motor connected.

Keep a table: ID, highest current, temperature, result. Servos with a clearly higher current than the others rub
somewhere. The speed is 10 degrees per second; `SPEED 5` to `SPEED 180` changes it, with a yes for more than 10. Above 60 only with nothing on the horn. The force is 10 % by default; `FORCE 15` is acceptable if a servo does not start at all, with a yes.
Thumb rotation: `SWEEP` only while the thumb connector is not mounted, ask before each one. With the connector only
small steps, otherwise it hits the frame.

## Step 6: Flash YeahHandRobot

1. Confirm: 12 V unplugged. Then plug in USB and upload `src/YeahHandRobot` as in step 3.
2. Once per board: `python tools/provision_hand.py --port <USB port> --serial <year>-00001 --model R`
   (`L` for a left hand). The password is stored in `hands_register.csv`, which Git ignores. Tell the person to keep
   a copy of it. The monitor script reads it from there.
3. Confirm: USB unplugged. Connect all six servos, still without tendons, then 12 V.
4. Remove the old pairing and pair again **within 120 seconds** after switching on. The name is now the name of the hand.

## Step 7: Bring the hand into operation

Use `--mode hand` and start with `--max-ma 500`. The motors can move at every line below, so each one needs a yes.

1. `INFO 1` to `INFO 6` in one call: all six answer. This does not move.
2. `"SERVICE ON" INSTALL`: all servos go to the position for fitting the tendons.
3. Unplug 12 V. The person fits spool and tendon of the **index finger only**, then plugs in 12 V.
4. `"SERVICE ON" INSTALL "LIM 1 100" "MOVE 1 3300"`: the right index finger must bend a little. If it stretches, the
   tendon is wound the wrong way round. The firmware cannot notice this. Stop and correct the winding.
5. `CALIBRATE`: takes up to a minute, then `POWER "FI 30" "FI 100" "FI 0"`, one call each.
6. `"SERVICE ON" INSTALL` again, unplug 12 V, fit the other tendons, plug in 12 V, `CALIBRATE`.
7. `POWER 30`, then `100`, then `0`, first without an object. Then a soft object.

After an emergency stop: find the cause, `RESET`, `CALIBRATE`. The normal limit of the script is 900 mA; use it only
when all fingers move freely with 500 mA or when a grasp on an object needs it, with a yes.

Never send `SWEEP`, `KTEST`, `CYCLE` or `SUPPLY TEST` to YeahHandRobot. They are research commands that move the hand for a
long time or lift its limits.
