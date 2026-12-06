# component distribution:

right limb:
- seeed studio xiao esp32
- PCA9685 servo driver
- right servo
- hbridge_p3
- 8x electromagnets
- small passive components (SS14 diode, voltage divider, pull-ups, status led)

central limb:
- 5V/3.2A buck regulator
- 1000uF 16V capacitor
- IMU
- hbridge_p1
- 8x electromagnets

left limb:
- 2S lipo
- xt30 plugs
- rocker switch
- jst-xh balance lead
- left servo
- h_bridge p2
- 8x electromagnets

# xiao esp32 pinout:
D0 -> PCA9685

D1 -> IMU

D2 -> VBAT ADC sense

D3 -> external status led

D4 -> I2C SDA

D5 -> I2C SCL

5V -> 5V input from UBEC


# I2C addresses:

0x40-> PCA9685 (CH0 right servo, CH1 left servo)

0x41 -> HBRIDGE_P3 PWM

0x42 -> HBRIDGE_P1 PWM

0x43 -> HBRIDGE_P2 PWM

0x44 -> INA219 shunt monitor (Part 3)

0x45 -> INA219 shunt monitor (Part 1)

0x46 -> INA219 shunt monitor (Part 2)

0x4A -> IMU

# wokwi diagram:

As part of this project i've created an editable wiring diagram in wokwi. To view it, open wokwi.com and create a new xiao esp32-s3 project

Then, replace the contents of the diagram.json with the one in the wokwi folder of this repo, and import into wokwi libraries.txt and all the custom chip files from this project
