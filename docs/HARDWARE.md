# Hardware
 
List of hardware components used in the ball-balancing robot.
 
## Bill of materials
 
| # | Component | Qty | Role in the system |
|---|-----------|-----|--------------------|
| 1 | Raspberry Pi 4 Model B, 8 GB | 1 | Main computer: image processing, ball detection, PID control |
| 2 | Heatsink set for Raspberry Pi 4B (DNG-18746) | 1 | Passive cooling of the Raspberry Pi |
| 3 | microSD card, class A1 (ADATA) | 1 | System storage |
| 4 | Camera module OV5647 (Raspberry Pi Camera Rev 1.3) | 1 | Tracks the ball position from below the plate |
| 5 | CSI ribbon cable, 15-pin, 30 cm | 1 | Connects the camera to the Raspberry Pi |
| 6 | PCA9685 16-channel PWM driver (I²C) | 1 | Generates PWM signals for the servos |
| 7 | Servo TowerPro MG90S (metal gear) | 3 | Actuators that tilt the plate |
| 8 | Ball joint (rod end) M3, aluminium – T-Max 01304A | 3 | Spherical joint between each leg and the plate |
| 9 | Acrylic disc Ø100 × 3 mm, clear | 1 | Platform the ball rolls on |
| 10 | Power supply 5 V / 4 A, DC plug 5.5/2.1 mm | 1 | Power for the servos |
| 11 | Power supply USB-C 5.1 V / 3 A | 1 | Power for the Raspberry Pi |
| 12 | DC socket 5.5/2.1 mm with screw terminals | 1 | Connects the servo power supply to the PCA9685 |
| 13 | 3D-printed parts (PLA) | set | Frame, cranks, rods and plate holders |
 
## Component details
 
### 1. Raspberry Pi 4 Model B (8 GB)
- **Role:** runs the control loop – camera capture, ball detection, PID control and servo commands.
- SoC Broadcom BCM2711, 4× Cortex-A72 @ 1.5 GHz
- 8 GB LPDDR4 RAM
- Interfaces used: MIPI CSI-2 (camera), I²C (PCA9685), Wi-Fi 802.11ac
- Power: 5 V / 3 A via USB-C
### 2. Heatsinks DNG-18746
- **Role:** prevent CPU throttling during continuous image processing.
- Aluminium heatsinks for the CPU, RAM and USB controller
### 3. microSD card (A1)
- **Role:** boot and system storage (Raspberry Pi OS Lite 64-bit).
- Application Performance Class A1
### 4. Camera OV5647 (Raspberry Pi Camera Rev 1.3)
- **Role:** the only sensor in the system – measures the ball position on the plate.
- Sensor OmniVision OV5647, 5 MP (2592 × 1944)
- Video modes: 1080p30, 720p60, 640 × 480 up to 90 fps
- Fixed-focus lens, field of view ≈ 72.4° (diagonal)
- Interface: MIPI CSI-2, 15-pin FFC
### 5. CSI ribbon cable
- **Role:** camera ↔ Raspberry Pi connection.
- 15-pin, 1 mm pitch, 30 cm
### 6. PCA9685 PWM driver
- **Role:** generates stable PWM signals for the servos; the Raspberry Pi sends target values over I²C.
- 16 channels, 12-bit resolution
- PWM frequency 24–1526 Hz (50 Hz used for servos)
- I²C address 0x40 (default)
- Logic supply 2.3–5.5 V, servo supply V+ up to 6 V
- On-board filter capacitor on the V+ rail
### 7. Servo TowerPro MG90S
- **Role:** one actuator per leg; rotates a crank that moves the plate edge up and down.
- Operating voltage 4.8–6.0 V
- Stall torque 1.8 kg·cm (4.8 V) / 2.2 kg·cm (6 V)
- Speed 0.10 s/60° (4.8 V) / 0.08 s/60° (6 V)
- Metal gears, rotation range ≈ 180°
- Control: PWM 50 Hz, pulse ≈ 500–2400 µs
### 8. Ball joints T-Max 01304A
- **Role:** spherical joint at the top of each leg, lets the plate tilt in two axes.
- M3 thread, 3 mm ball bore, aluminium
### 9. Acrylic disc
- **Role:** the balancing surface; transparent so the camera can see the ball from below.
- Clear PMMA, Ø100 mm, 3 mm thick
### 10. Servo power supply
- **Role:** separate power source for the servos.
- 5 V DC, 4 A, plug 5.5/2.1 mm
### 11. Raspberry Pi power supply
- **Role:** stable power for the Raspberry Pi, independent of the servo load.
- 5.1 V DC, 3 A, USB-C
### 12. DC socket
- **Role:** connects the servo power supply to the PCA9685 V+ / GND terminals.
- 5.5/2.1 mm, screw terminals
### 13. 3D-printed parts
- **Role:** robot frame and mechanism – base plates, servo mounts, cranks, rods and plate holders.
- Material: PLA
 
