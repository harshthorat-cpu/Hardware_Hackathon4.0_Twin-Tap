# TwinTap | Controller PCB

TwinTap uses two moving probes to test bare PCBs for open circuits and shorts.  
A socketed Glyph ESP32-S3 controls probe motion and reads the voltage between the tips.  
Five headers connect to external ULN2003 drivers for the two swing arms, two racks, and PCB lift.  
BSS138 MOSFETs generate complementary signals for three drivers, saving six GPIO pins.  
Two endstop inputs let the controller home the left and right racks independently.  
Status LEDs and three buzzer outputs provide visual and audible feedback during testing.  
The 100 × 80 mm KiCad layout features ground pours on both layers and four M3 mounting holes.

## PCB layout

![TwinTap copper routing and ground pours on both layers](images/layout.webp)

## 3D view

![TwinTap controller with central Glyph sockets, five motor headers, and screw terminals](images/assembly.webp)

## Schematic

[Open the full-resolution schematic](images/schematic.png)

![TwinTap schematic showing the motor interfaces, endstops, probe circuit, and indicators](images/schematic.png)
