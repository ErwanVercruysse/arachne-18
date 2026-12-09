# ARACHNE-18

A six-legged walking robot: 18 Feetech STS3215 servos (three per leg), 3D-printed parts and a Raspberry Pi 4. The servos run from our own CNC-milled [control board](cad/pcb) with an ESP32-S3 SuperMini, connected to the Pi over USB.

![ARACHNE-18 v4, rendered from the CAD](docs/images/cad-overview.png)

## Where we are

- **Done:** the chassis and six v4 legs are printed and built, all 18 servos are wired and calibrated, and the Rev4 board is milled.
- **Works on the robot:** scripted moves (stand, walk, spin, dance) and gamepad control.
- **Not yet:** the top shell is not on and there is no camera.
- **Simulation only:** the self-walking and learned controllers have not run on the real robot yet.

## What's where

| Folder | What's in it |
|---|---|
| [`print/`](print) | STL files to print |
| [`cad/`](cad) | 3D model (STEP), the [control board](cad/pcb) and the [electronics plate](cad/electronics_plate) it sits on |
| [`tools/`](tools) | Code that runs on the robot |
| [`firmware/`](firmware) | ESP32 firmware for the servo bus |
| [`calibration/`](calibration) | Servo zero positions and joint limits |
| [`simulation/`](simulation) | MuJoCo model of the robot |
| [`training/`](training) | Training gaits in simulation |
| [`docs/`](docs) | Guides, pictures and the project web page |

## Start here

- **Build it:** [build guide](docs/build-guide.md), [print list](print/print_bom.csv) and [hardware list](docs/hardware-bom.csv)
- **Run the robot:** [robot software](docs/robot-software.md)
- **Run the simulation:** [setup](docs/another-computer.md), then the [simulation guide](docs/simulation.md)
- **CAD in Onshape:** [assembly](https://cad.onshape.com/documents/88edbeda4232642329938c14/w/19f5435855c2974f02fa7c68/e/916e6d95108202647e946643)

## Team

Made by the ARACHNE-18 team at maakleerplek.

The servo model uses [BAM](https://github.com/Rhoban/bam) and the simulation uses [MuJoCo](https://github.com/google-deepmind/mujoco); see [third-party notices](THIRD_PARTY_NOTICES.md). No license has been chosen for the project yet.
