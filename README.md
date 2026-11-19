# Unibots; reconfigurable modular robots

With this project I aimed to create a reconfigurable, modular robot capable of adapting to any situation or environment.

The robot is made up of a multitude of identical sub-units, or "unibots" which can be reconfigured to adapt the robot for various tasks. Three possible such configurations are shown below:

<img width="695" height="336" alt="image" src="https://github.com/user-attachments/assets/01f79e7e-756f-4191-8b4d-8990db8e2a14" />

# Design architecture of the unibot:

Each individual bot consists of three main limbs, with two rolling contact geared joints between the limbs. Each joint is powered by a servo motor, and is capable of 330 degrees of rotation.

img

Each unibot has 24 electromagnets, evenly distributed across its sides. By powering them on or off, a unibot can latch onto other robots.

Electronic components are distributed equally among the three hollow limbs of the unibot:

img

However, ample amounts of empty space are left available for upgrades such as additional sensors, larger motors, or an increased battery capacity.
The base design of the robot is designed with a xiao esp32 microcontroller, an mpu6050 imu for angle and acceleration sensing, and fsajdflasjflsajk
Currently, unibots must be reconfigured by hand.

# Manufacture and assembly:

To enable fast and cost-effective deployment of these robots at scale, their design has been optimized for low-cost, minimal-assembly manufacture. When components are purchased in bulk, total cost per robot can be decreased to under £80.

Parts are fastened with m3 bolts and captive nuts. This makes disassembly simple and non-destructive, so damaged parts can be swapped out in minutes.

All custom parts can be manufactured on a domestic FDM 3D-printer.
