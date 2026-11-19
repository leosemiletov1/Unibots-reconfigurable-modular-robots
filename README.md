# Unibots; reconfigurable modular robots

With this project I aimed to create a reconfigurable, modular robot capable of adapting to any situation or environment.

The robot is made up of a multitude of identical sub-units, or "unibots" which can be reconfigured to adapt the robot for various tasks. Three possible such configurations are shown below:

<img width="695" height="336" alt="image" src="https://github.com/user-attachments/assets/01f79e7e-756f-4191-8b4d-8990db8e2a14" />

# Design architecture of the unibot:

Each individual bot consists of three main limbs, with two rolling contact geared joints between the limbs. Each joint is powered by a servo motor, and is capable of 330 degrees of rotation.

<img width="619" height="320" alt="image" src="https://github.com/user-attachments/assets/2842370d-7a5e-40a1-bb59-0f24b4c6b393" />
<img width="657" height="101" alt="image" src="https://github.com/user-attachments/assets/742aba9d-1ff5-4d48-b180-6c7a041c399e" />


Each unibot has 24 electromagnets, evenly distributed across its sides. By powering them on or off, a unibot can latch onto other robots.

Electronic control components, such as the esp32 and motor drivers are mainly contained in the left valence limb, while the battery is in the central limb. The right valence limb is left entirely empty:

<img width="742" height="116" alt="image" src="https://github.com/user-attachments/assets/cfa13068-fbd4-4dc6-acd8-3685405428e1" />

This space is left available for upgrades such as additional sensors, larger motors, or an increased battery capacity.

Currently, unibots must be reconfigured by hand.

# Manufacture and assembly:

To enable fast and cost-effective deployment of these robots at scale, their design has been optimized for low-cost, minimal-assembly manufacture. When components are purchased in bulk, total cost per robot can be decreased to under £80.

Parts are fastened with m3 bolts and captive nuts. This makes disassembly simple and non-destructive, so damaged parts can be swapped out in minutes.

All custom parts can be manufactured on a domestic FDM 3D-printer.
