# Software Architecture

## Overview

The project follows a modular software architecture consisting of four main components: `core`, `vision`, `control`, and `hardware`. Each component has a distinct responsibility, separating application coordination, image processing, control logic, and hardware interaction.

## Module Responsibilities

### Core (`src/core/`)

Responsible for application initialization, lifecycle management, and coordination of the main system components.

### Vision (`src/vision/`)

Responsible for image processing, ball detection, and position estimation using computer vision techniques.

### Control (`src/control/`)

Responsible for implementing the PID-based feedback control algorithm. It processes ball position measurements, calculates the deviation from the target position, and determines the corrective actions required to stabilize the ball.

### Hardware (`src/hardware/`)

Responsible for interfacing with the physical components of the balancing system, including actuators and other hardware devices.
