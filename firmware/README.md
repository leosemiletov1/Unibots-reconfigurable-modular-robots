## WARNING! This code is currently untested, and may have unforeseen bugs or glitches

This is the firmware which runs on each xiao esp32. Every robot runs the exact same firmware, with its own unique ID and wifi settings

What each file does:
- src/main.cpp - main loop, setup, and tying everything together
- src/config.h - pins, I2C addresses, servo limits, and battery voltage thresholds
- src/servos.cpp - drives the two DSSERVO BLS4355 servos through the PCA9685 (0x40, CH0 right, CH1 left) and gates OE# on D0
- src/magnets.cpp - controls the three per-segment DRV8833 H-bridge boards (0x41..0x43) for north/south polarity, pull-in/hold PWM, and degauss pulses, plus reads the INA219 shunts (0x44..0x46)
- src/imu.cpp - reads roll, pitch, and yaw from the GY-BNO085 (0x4A) in Part 1
- src/comms.cpp - Wi-Fi UDP packets (50 Hz commands in, telemetry out)
- src/safety.cpp - battery voltage monitoring on D2, low-voltage warning/cutoff, and e-stop handling
- src/storage.cpp - saves module ID, Wi-Fi credentials, and servo trims to flash (NVS)
- src/serial_cli.cpp - USB serial commands for bench testing and initial setup

How ro flash the code:
- open firmware/ in VScode with the platformio extension installed
- plug a usb-c cable into the port of the esp32
- Run PlatformIO: Upload (or pio run -t upload from the terminal)

Initial setup over serial:
- open the serial monitor at 115200 baud and run:


scan

id 1

wifi YourNetwork YourPassword

trim 0.0 0.0

info


- scan checks that all 8 I2C devices respond (0x40..0x46 and 0x4A).
- id sets this module's number (saved in flash so you don't need to re-flash).
- wifi saves your Wi-Fi details and reconnects.
- trim adjusts mechanical zero offsets for both joints (up to +/-15 deg).
- info prints ID, IP, battery voltage, IMU reading, and shunt currents

