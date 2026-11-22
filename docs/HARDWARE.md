# Hardware Documentation

## Overview

This document describes the hardware components selected for the vision-based PID ball balancing system. A camera tracks the ball on a tilting plate, a Raspberry Pi computes the correction using a PID controller, and servo motors tilt the plate to keep the ball at the target position.

## Component Summary

| # | Component | Qty | Subsystem |
|---|---|---|---|
| 1 | Raspberry Pi 4 Model B (8GB) | 1 | Computing |
| 2 | ADATA microSDHC 32GB card | 1 | Computing |
| 3 | USB-C power supply 5.1V / 3A | 1 | Computing |
| 4 | OdSeven OV5647 5MP camera | 1 | Vision |
| 5 | CSI ribbon cable, 15 cm | 1 | Vision |
| 6 | MG90S micro servo | 3 | Actuation |
| 7 | PCA9685 16-channel PWM driver | 1 | Actuation |
| 8 | 5V / 4A power supply (5.5 × 2.1 mm) | 1 | Power |
| 9 | DC barrel jack with screw terminals | 1 | Power |
| 10 | H03VVH2-F cable, 2 × 0.5 mm² | 1 | Power |
| 11 | Electrolytic capacitor 1000 µF / 16V | 1 | Power |
| 12 | JustPi jumper wire set, 20 cm | TBD | Wiring |
| 13 | Plexiglass disc Ø100 × 3 mm | 1 | Mechanics |

## 1. Computing Unit

### 1.1 Raspberry Pi and Storage

**Component:** Raspberry Pi 4 Model B (8GB RAM, Wi-Fi) with ADATA microSDHC card (32GB)

Main controller. Runs the vision algorithm, the PID controller, and servo communication. The microSD card is the primary storage and holds the operating system, project software, and configuration files.

| Parameter | Value |
|---|---|
| Model | Raspberry Pi 4 Model B |
| RAM | 8GB LPDDR4 |
| Wireless | Dual-band Wi-Fi (2.4GHz / 5GHz) |
| Interfaces | GPIO, I2C, SPI, UART, CSI, USB, micro-HDMI |
| Storage | ADATA microSDHC, 32GB |

### 1.2 Raspberry Pi Power Supply

**Component:** USB-C Power Supply (5.1V / 3A)

Provides stable power to the Raspberry Pi.

| Parameter | Value |
|---|---|
| Output voltage | 5.1V DC |
| Maximum output current | 3A |
| Connector | USB-C |

## 2. Vision System

### 2.1 Camera

**Component:** OdSeven Camera HD OV5647 5MP for Raspberry Pi

Captures images of the plate for ball detection and position estimation.

| Parameter | Value |
|---|---|
| Sensor | OmniVision OV5647 |
| Resolution | 5 MP (2592 × 1944) |
| Interface | CSI |
| Compatibility | Raspberry Pi (third-party module) |

### 2.2 Camera Ribbon Cable

**Component:** Raspberry Pi Camera Ribbon Cable (15 cm, 15-pin, 1 mm pitch)

Connects the camera to the Raspberry Pi CSI port.

| Parameter | Value |
|---|---|
| Length | 15 cm |
| Conductors | 15 |
| Pitch | 1 mm |
| Type | Flat Flexible Cable (FFC) |

## 3. Actuation System

### 3.1 Servo Motors

**Component:** MG90S Micro Servo (180°)

Tilt the plate according to the PID controller output.

| Parameter | Value |
|---|---|
| Model | MG90S |
| Rotation range | 180° |
| Gear material | Metal |
| Control signal | PWM (typically 50 Hz) |
| Operating voltage | 4.8 – 6V |

### 3.2 PWM Servo Driver

**Component:** PCA9685 16-Channel PWM/Servo Controller

Generates PWM signals for the servos on command from the Raspberry Pi, offloading timing from the Pi.

| Parameter | Value |
|---|---|
| Controller | PCA9685 |
| Channels | 16 |
| PWM resolution | 12-bit |
| PWM frequency | 24 – 1526 Hz (programmable) |
| Interface | I2C (default address 0x40) |

## 4. Power Supply and Distribution

### 4.1 Servo Power Supply

**Component:** Switching Power Supply (5V / 4A, 5.5 × 2.1 mm DC plug)

Dedicated power source for the servos, separate from the Raspberry Pi supply.

| Parameter | Value |
|---|---|
| Output voltage | 5V DC |
| Maximum output current | 4A |
| Connector | 5.5 × 2.1 mm DC plug |

### 4.2 DC Power Connector

**Component:** DC Barrel Jack (5.5 × 2.1 mm) with Screw Terminals

Connects the servo power supply to the power wiring.

| Parameter | Value |
|---|---|
| Type | DC barrel jack |
| Dimensions | 5.5 × 2.1 mm |
| Termination | Screw terminals |

### 4.3 Power Cable

**Component:** H03VVH2-F Cable (2 × 0.5 mm²)

Carries power from the DC connector to the servo power circuit.

| Parameter | Value |
|---|---|
| Type | H03VVH2-F (flat, flexible, PVC) |
| Conductors | 2 |
| Cross-section | 0.5 mm² |

### 4.4 Electrolytic Capacitor

**Component:** JCCON CHONG Low ESR Electrolytic Capacitor (1000 µF, 16V)

Connected across the servo supply to absorb current spikes and reduce voltage drops during servo movement.

| Parameter | Value |
|---|---|
| Capacitance | 1000 µF |
| Rated voltage | 16V |
| Type | Electrolytic, low ESR |

## 5. Wiring and Connections

### 5.1 Jumper Wire Set

**Component:** JustPi Jumper Wire Set (20 cm)

Signal connections between the Raspberry Pi, PCA9685, and other components.

| Parameter | Value |
|---|---|
| Brand | JustPi |
| Length | 20 cm |

## 6. Mechanical Components

### 6.1 Movable Plate

**Component:** Transparent Plexiglass Disc (Ø100 mm, 3 mm thick)

Surface on which the ball rolls. Tilted by the servos to control the ball position.

| Parameter | Value |
|---|---|
| Material | Plexiglass (PMMA) |
| Shape | Circular disc |
| Diameter | 100 mm |
| Thickness | 3 mm |
| Color | Transparent |

## 7. Design Notes

- The servo supply and the Raspberry Pi must share a common ground (GND).
- A transparent plate may reduce ball detection reliability. A contrasting ball and uniform background are recommended.
- The electrolytic capacitor is polarized and must be connected with the correct polarity.
