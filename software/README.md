## WARNING! This code is untested with physical robots, and may have unforeseen bugs or glitches

This is the python code that runs on a laptop/pc, and is used to control the coordination of multiple unibots. It also has a 3d sim for testing gaits virtually.

## Setup:

needs python 3 and numpy

## How to run it:

running "python -m unibot_control.main" from the root of the repo opens the 3d simulator in dog quadruped configuration.

other options:
python -m unibot_control.main --config claw
python -m unibot_control.main --live --config dog
python -m unibot_control.main --live --headless --config dog

"--config dog" or "--config claw" picks which configuration the robot is in (currently i have only preprogrammed two quadruped configurations, though plan to add more soon)
"--live" connects to real esp32 unibots over WiFi at 50Hz
"--headless" runs a plain terminal control loop with no 3D window.

## Control:

Startup always begins in PAIR mode (all modules flat on the table with magnets off). Normal flow is P (pair) -> M (assemble) -> Space (stand).

Keybinds:

P - pair/idle mode (0 deg, all magnets off)
M - pre-pose modules and turn on docking faces with opposite north/south polarity so you can snap them together
I - blink each module's status LED in turn so you can tell which ID is which on the table
Space - stand up / stop walking
U - lower flat onto the table and fire a short reverse degauss pulse to undock cleanly
W / S - walk forward / backward
Q / E - turn left / right
A / D - strafe left / right in Claw mode, or turn in Dog mode
C - crouch / stand
1 / 2 - switch between Dog and Claw configs (resets safely to PAIR mode)
G - toggle Dog gait between creep and trot
R - reset robot position to the center of the floor
X - emergency stop (e-stop)

You can also click the buttons on screen, and drag/scroll in the 3D view to orbit and zoom.
