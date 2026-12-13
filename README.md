# Unibots; reconfigurable modular robots

With this project I aimed to create a reconfigurable, modular robot capable of adapting to any situation or environment.

The robot is made up of a multitude of identical sub-units, or "unibots" which can be reconfigured to adapt the robot for various tasks. Four possible such configurations are shown below:

<img width="677" height="265" alt="image" src="https://github.com/user-attachments/assets/e9edff20-e4ca-41cb-ba81-91daedcea86b" />

## Design inspiration and iteration:

Most existing robots are created for completing a single specialized task (like assembling a specific product), and are typically incapable of effectively completing any other task. This means that once they become obsolete or EOL, there is little to no way for them to be repurposed effectively. Eventually they often become e-waste or abandoned.

With this project i wanted to create a robot capable of changing its own appearance and configuration in order to adapt to various tasks or situations. It would be composed of many identical sub-units (or "unibots") that could mate to each other with electromagnets. Some of my primary inspiration for this came from the following projects:

The PolyBot-G3 made by researchers from the university of Pennsylvania;
<img width="723" height="900" alt="image" src="https://github.com/user-attachments/assets/291246ac-dfe6-4f83-bcad-3b2247a48db6" />

The YaMoR robot:
<img width="99" height="150" alt="image" src="https://github.com/user-attachments/assets/f46959c3-835a-49e2-9b3f-e437a9e15861" />
<img width="700" height="294" alt="image" src="https://github.com/user-attachments/assets/eb203d2e-86b4-431d-a9b6-6aa611c61522" />

The M-TRAN robot:
<img width="850" height="667" alt="image" src="https://github.com/user-attachments/assets/10c89d93-4ea3-4cf6-be65-13c84736c860" />

By researching these previous projects, i was also able to identify several key weaknesses present within my planned design, and how i could improve upon them.

Firstly, many of these previous robots had significant issues with the strength of electromagnets under lateral shear forces. When electromagnets become misaligned by even a few millimeters their pulling force can drop significantly. To reduce this effect, i introduced circular rings into my design that would go around bonded magnet pairs and prevent them from slipping sideways. This would also have the added benefit of preventing dust and debris from entering the space between two bonded magnets.

A second issue that i identified was the rapid scaling of torque at a robot's base joint. When multiple unibots are attached in a row, the joint at the very base experiences high loads. Because of this, previous modular robot projects were only able to chain several robot units together until the torque became too much to handle. To account for this in my design, i had to switch from 20kg*cm brushed servo motors to 55kg *cm brushless servo motors. 

## Design architecture of the unibot:

Each individual bot consists of three main limbs, with two rolling contact geared joints between the limbs. Each joint is powered by a servo motor, and is capable of 330 degrees of rotation.

<img width="718" height="272" alt="image" src="https://github.com/user-attachments/assets/220075c7-26cd-4926-b2c8-ddbd2fbaacf6" />
<img width="674" height="244" alt="image" src="https://github.com/user-attachments/assets/c0c00281-dc1e-4285-97e1-5f2608083b18" />
<img width="560" height="320" alt="image" src="https://github.com/user-attachments/assets/e2eba1b7-a509-47b1-a0ec-a99d07c800be" />
<img width="524" height="350" alt="image" src="https://github.com/user-attachments/assets/8630e144-e9df-4528-aa56-ad67cd1969a6" />

Each unibot has 24 electromagnets, evenly distributed across its sides. By powering them on or off, a unibot can latch onto other robots.

Electronic components are distributed equally between the three hollow limbs, though plenty of additional space is left available for upgrades such as additional sensors, larger motors, or an increased battery capacity:

<img width="647" height="129" alt="image" src="https://github.com/user-attachments/assets/2dfd18d7-2b27-4334-92a5-da22b9b46675" />


## Reconfiguration of the unibots:

The primary goal of this project was to create a robot that could be reconfigured to suit any task and environment. Currently, unibots must be reconfigured by hand, since they have no ability to autonomously sense each other's position.

Removable circular rings are affixed at every magnet joint. This prevents shear forces from acting upon the magnets and detaching them from each other.

Because magnets are driven with bidirectional h-bridges, two mated magnet faces can be given opposite polarities to increase total pulling force. When undocking, a reversed current pulse can be sent to the magnets, repelling the bonds between magnets and disassembling the bots.

Some of the possible configurations are as follows:

A dog-like quadruped design

<img width="398" height="279" alt="image" src="https://github.com/user-attachments/assets/0367fd15-5638-4f54-8aef-7ccc902cb674" />
<img width="436" height="287" alt="image" src="https://github.com/user-attachments/assets/0b031fd0-7408-40f7-b554-46dc051983f5" />

A claw-like quadruped design

<img width="383" height="371" alt="image" src="https://github.com/user-attachments/assets/3f6c487b-10a6-4768-b0d6-37597f8fa99b" />
<img width="341" height="328" alt="image" src="https://github.com/user-attachments/assets/19e3b4c9-c45e-4062-a3d7-6f79b64283dc" />
<img width="362" height="340" alt="image" src="https://github.com/user-attachments/assets/ecbffbba-adf2-45cd-a569-ac65b920058b" />

A rolling wheel design

<img width="557" height="272" alt="image" src="https://github.com/user-attachments/assets/755583f9-1a66-4542-83ea-c779b7cbf0cd" />
<img width="311" height="278" alt="image" src="https://github.com/user-attachments/assets/ad1bfb78-cef1-4701-bccf-1a4f27f73ca7" />

A 4-axis delta manipulator platform

<img width="449" height="355" alt="image" src="https://github.com/user-attachments/assets/4283e68b-e336-49d6-9f76-5e790328996e" /> <img width="400" height="286" alt="image" src="https://github.com/user-attachments/assets/cab0df05-dbea-4263-b77d-bed9fa3cf35b" /> <img width="360" height="317" alt="image" src="https://github.com/user-attachments/assets/af128d76-45e6-4233-ba83-0794a2d64832" />

## Electronics, firmware, and control:

Each unibot is controlled with a seeed studio xiao esp32 microcontroller, and uses an imu for angle + inertia sensing. It is powered with a 2s lipo pack which can be switch on and off with a switch mounted on the outside of the unibot.

Each limb carries its own I2C H-bridge and INA219 current sense board. This helps decrease cross-limb wiring to only essential power and signal cables. The PCA9685 has its output-enabled pin pulled high on reset so servos wont twitch during boot-up.

- unibot esp32 firmware is in the firmware/ folder. It contains the platformio project for the xiao esp32. Each unibot runs the same firmware, with individual ID numbers, wifi credentials, and servo trims saved in flash memory

- control software is in the software/ folder. It is a python program that controls the coordination of multiple unibots over wifi at 50Hz.

- interactive circuit diagrams are in electronics/wokwi/

## Manufacture and assembly:

To enable fast and cost-effective deployment of these robots at scale, their design has been optimized for low-cost, minimal-assembly manufacture. When components are purchased in bulk, total cost per robot can be decreased to under £130.

Parts are fastened with m3 and m2 bolts into captive nuts or heat-set inserts. This makes disassembly simple and non-destructive, so damaged parts can be swapped out in minutes. Bottom covers allow for access of the electronics without the removal of any other parts. All bores also have self-forming 3d printed thread for added support.

All custom parts can be manufactured on a domestic FDM 3D-printer, primarily form PETG-CF filament, with TPU end bumpers.

To build one:
- Check the BOM.csv
- Print the STL's, along with the gear mesh and spigot hole test jigs
- Follow the step-by-step build guide in assembly_guide.md and the wiring diagram in images/electronics/wiring_diagram.png
- Flash firmware over usb, run scan and trim commands, and connect with the code in software/

## Notes:

all m3 screw bores use self-forming 3d printed threads adapted from thomas sanlader's design (toms3d.org)
