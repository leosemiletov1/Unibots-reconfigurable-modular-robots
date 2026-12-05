# Unibots; reconfigurable modular robots

With this project I aimed to create a reconfigurable, modular robot capable of adapting to any situation or environment.

The robot is made up of a multitude of identical sub-units, or "unibots" which can be reconfigured to adapt the robot for various tasks. Three possible such configurations are shown below:

<img width="695" height="336" alt="image" src="https://github.com/user-attachments/assets/01f79e7e-756f-4191-8b4d-8990db8e2a14" />

# Design architecture of the unibot:

Each individual bot consists of three main limbs, with two rolling contact geared joints between the limbs. Each joint is powered by a servo motor, and is capable of 330 degrees of rotation.

<img width="619" height="320" alt="image" src="https://github.com/user-attachments/assets/2842370d-7a5e-40a1-bb59-0f24b4c6b393" />
<img width="657" height="101" alt="image" src="https://github.com/user-attachments/assets/742aba9d-1ff5-4d48-b180-6c7a041c399e" />


Each unibot has 24 electromagnets, evenly distributed across its sides. By powering them on or off, a unibot can latch onto other robots.

Electronic components are distributed equally between the three hollow limbs, though plenty of additional space is left available for upgrades such as additional sensors, larger motors, or an increased battery capacity.

# Reconfiguration of the unibots:

The primary goal of this project was to create a robot that could be reconfigured to suit any task and environment. Currently, unibots must be reconfigured by hand, since they have no ability to sense their spatial position.

Circular rings are affixed at every magnet joint. This prevents shear forces from acting upon the magnets and detaching them from each other.

When undocking, a reversed current pulse can be sent to the magnets, repelling the bonds between magnets and disassembling the bots.

Some of the possible configurations are as follows:

A dog-like quadruped design

A claw-like quadruped design

A rolling wheel design

A 4-axis delta manipulator platform

# Manufacture and assembly:

To enable fast and cost-effective deployment of these robots at scale, their design has been optimized for low-cost, minimal-assembly manufacture. When components are purchased in bulk, total cost per robot can be decreased to under £130.

Parts are fastened with m3 bolts and captive nuts. This makes disassembly simple and non-destructive, so damaged parts can be swapped out in minutes.

All custom parts can be manufactured on a domestic FDM 3D-printer, and are designed to be printed from PETG-CF and TPU 90A.

An assembly guide is included in this repo
