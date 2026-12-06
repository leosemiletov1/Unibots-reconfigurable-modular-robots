# Assembly guide for a singular Unibot:

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/b6bfa712-6331-430b-9836-d795fbec00e9" />

# 1; 3D print post-processing + preparation

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/964da3b9-6366-4e65-b47b-d578de69e266" />

- To make the parts easier to print, they include 0.3mm films over some of the screw bores. Pierce the 2 dome-screw counterbores in each carrier_top, the planet clamp hole in each carrier_bottom, and the 2 semicircular flange holes in each cradle_cover.
  
- Pierce the bottom skin of each planet_cap, the 2 cradle-flange nut-slot roofs inside each outer limb, the 18 cover-boss nut-slot roofs, and the 4 captive M2 nut-slot skins (2 in Part 1 IMU bosses, 2 in Part 3 XIAO bosses).

- Next, press in the 3.2mm steel rods into the planet and sun spigots of each carrier_top and carrier_bottom. Planet spigots need 9.75mm rods, and sun spigots need 9.3mm rods

- Preload all captive m2 and m3 nuts into the 3d-printed parts

# 2; Planet cap and bearing insertion

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/9aff54f7-72e5-44af-82e1-73a8d07d7193" />

- first, preload m3 nuts into both planet caps, and drop them into the middle limb center bores. Make sure that the nut is on the internal side of the planet cap.

- then, press four MR148ZZ bearing into the lower and upper seats of both bores

- press one MR148ZZ bearing into each of the outer limb cradle covers

# 3; Electromagnet installation

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/ac997091-0f48-469c-9c9d-9a30648c2099" />

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/381740ef-0fd0-4e09-8f5f-02a5048bc45b" />


- if any of the electromagnets have jst plugs installed, cut them off and strip the ends of the wires to leave ~8mm of uninsulated wire at the end

- press the electromagnets into each of the 24 magnet pockets. To do so, first route each electromagnet's cable through the cutout on the side of each pocket, then rotate it into place and press down to seat it.

- use tape to label the wires of the electromagnets, to make identifying them easier during soldering

- make sure that the thicknesses of all the electromagnets are matched up to the depths of their pockets - some of the electromagnets have a thickness of 8mm, while others have a thickness of 11mm

- use 6mm m3 screws to secure each electromagnet in place. The screws are inserted from inside the limb.

# 4; Install servo motors into cradles and route servo wires

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/4a7ff13e-9ce3-48c8-b8f3-3f6e5c7cf96b" />

- insert the servo from the side, and secure it in place with 8mm m2 screws.

- bend the servo wires around the side of the servos, as shown in the diagram

- repeat for both outer limb servo cradles

# 5; solder and install right limb electronics

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/0366c4ae-ab39-422f-b6c6-a373e56e4192" />

- cut off any jst plugs on the ends of the servo or electromagnet wires, and strip the ends of each wire to leave ~8mm uninsulated

- solder the right limb electronics (esp32, pca9685, hbridge_p3, led, resistors), making sure to periodically try inserting the components into the unibot limb, to ensure that everything fits

- use 18awg wire for the primary + and - rails, and 26awg wire for the 3v3 rail and all logic/pwm signals. Use the magnet's stock 24-26awg wires.

- once all the electronics have been soldered, insert and fasten them into the limb;

- first, place the esp32 into position, and fasten the 3d-printed esp32 clamp using two 6mm m2 screws

- then, position the pca9685 and hbridge into the limb cavity. The pca9685 should be tilted sideways to fit.

- finally, insert the status led into its hole and glue it into place, then route the cross-joint wires through the two small holes to the side of the rolling contact joint. Make sure to leave plenty of additional wire length for the cross-joint wires.

# 6; solder and install central hub electronics

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/774247a5-cb9c-42e5-ac2e-46e2b2787ef7" />

- cut off any jst plugs on the ends of the electromagnet wires, and strip the ends of each wire to leave ~8mm uninsulated

- presolder 28awg wires to the imu, and use two 6mm m2 screws to fasten it to its standoff mount. Make sure that its BNO085 IC is facing down, into the wall of the internal limb cavity

- route the inter-limb wires from the right limb, into the central limb too

- solder the rest of central limb electronics, as per the wiring diagrams in this repo.

- use 18awg wire for the primary + and - rails, and 26awg wire for the 3v3 rail and all logic/pwm signals. Use the magnet's stock 24-26awg wires.

- once all the electronics have been soldered, insert and fasten them into the limb as shown in the diagram

# 7; solder and install left limb electronics

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/ddb3f2d4-8470-43cd-9bd9-e89ecdf11d5d" />

- cut off any jst plugs on the ends of the electromagnet wires, and strip the ends of each wire to leave ~8mm uninsulated

- solder two 18awg leads to the main switch, and press it into the cutout at the top of the limb until it clicks into place. Make sure that it is switched off.

- route the inter-limb wires from the central limb into this limb too

- solder the rest of left limb electronics, as per the wiring diagrams in this repo.

- use 18awg wire for the primary + and - rails, and 26awg wire for the 3v3 rail and all logic/pwm signals. Use the magnet's stock 24-26awg wires.

- once all the electronics have been soldered, insert and fasten them into the limb as shown in the diagram. Place the h-bridge in first, then the battery pack afterwards.

- use thin foam/double sided tape to line the sides of the limb and stop the lipo from rattling around. Keep the xt30 plugs unplugged for now.

# 8; close up servo cradles and seal the electronics inside

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/4a333a86-ece9-4180-8c62-70a06903d4bb" />

- turn on the main switch (while keeping the xt30 connectors unplugged), and use a multimeter to check for any shorts between V_BAT+ and GND, 5V_REG and GND, and 3V3 and GND. Check continuity from the xiao's sda/scl all the way to the left limb's h-bridge

- then, fasten all three bottom cradles;

- first, drive two 16mm m3 screws into the two semicircular flange counterbores around each servo axis, and then fasten six 8mm m3 screws around then perimeters of each cover

- make sure to go slowly, so you can check for any pinched or trapped wires

# 9; assemble both joints

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/14629da4-4c3b-43cd-a72b-c7461912e2e1" />

- repeat the following steps for both joints:

- mesh the herringbone gears, making sure that they are completely straight

- then, install the carrier_bottom piece, and fasten it with two 12mm m3 screws. Make sure that they fully fasten into the two planet caps.

- fit the 25t servo horn so that it is completely straight, and tighten it using the two m2 screws on the sides. Don't fasten the central servo shaft screw yet.

- push the carrier_top piece down so that it goes over the servo horn and sits flush with the top of the joint. Fasten it to the servo horn using 5mm and 6mm dome-head screws. Make sure not to over-tighten the 6mm servo-shaft screw

# 10; attach tpu end bumpers

<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/25be1812-f828-403e-84e2-5e1696084a9b" />

- slide on the two tpu end bumpers, and fasten them using 8x 6mm m2 dome-head screws

- Make sure that the usb-c port opening is positioned correctly for the esp32's usb port

# 11; flashing and calibration

- flash firmware while the battery is disconnected;
- Open firmware/unibot_esp32s3/ in VS Code + PlatformIO.
- Plug a USB-C cable into Part 3's distal tip and click PlatformIO: Upload

- run "scan" over the serial monitor, and verify that all 8 i2c devices respond
