# Dashboard

Shows angle, current, load, temperature and voltage of the servos connected to a board with ServoTest. One of them is
chosen and can be moved, STOP switches off all of them.
It talks to the board directly over Wi-Fi. It moves one servo at a time; YeahHandRobot still uses Bluetooth.

1. Flash `firmware/src/ServoTest` (needs the Arduino library "WebSockets" 2.7.2 besides SCServo).
2. 12 V unplugged, USB plugged in: `python firmware/tools/wifi_setup.py --port <USB port>`. It asks for the network
   (2.4 GHz) and writes `dashboard/.env.local` with the access token. Git ignores this file.
   With `--hotspot NAME` the board opens its own network, and the computer has to join that one.
3. In this folder: `npm install`, then `npm run dev` and open the address it prints. Node 18 or newer.

"Open and close" moves the ticked motors one after the other between two positions saved in this browser. Move a motor
to each position by hand steps and save it; the buttons never go past a saved position and end at the first problem.

STOP and the space bar switch the torque off. The board also stops a movement by itself: at 500 mA, when the servo is
blocked, and about 1.5 s after the page was closed or lost the connection. The 12 V plug is still the emergency stop.
The connection is not encrypted, so use it only in your own network, and do not publish a build: it contains the token.

Without hardware: `npm run mock`, and in a second terminal
`VITE_HAND_HOST=localhost:8081 VITE_HAND_TOKEN=mock npm run dev`.
