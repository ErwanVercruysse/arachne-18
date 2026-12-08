# ARACHNE-18

A six-legged walking robot: 18 Feetech STS3215 servos (three per leg), 3D-printed parts, a Raspberry Pi 4 and our own ESP32-S3 controller board.

![ARACHNE-18 v4, rendered from the CAD](assets/cad-overview.png)

## Where we are

- **Done:** the chassis and six v4 legs are printed and built, and all 18 servos are wired and calibrated.
- **Works on the robot:** scripted moves (stand, walk, spin, dance) and gamepad control.
- **Not yet:** the top shell is not on, there is no camera, and our own controller board still has to be milled.
- **Simulation only:** the self-walking and learned controllers have not run on the real robot yet.

## What's where

| Folder | What's in it |
|---|---|
| [`cad/`](cad) | 3D model (STEP files) and the PCB designs: [`brain_mini`](cad/brain_mini) is the current board, [`brain_pcb`](cad/brain_pcb) the older CM5 version |
| [`print/`](print) | STL files to print, and a [print pack](print/ARACHNE_18_v4_print_pack.zip) with everything in one zip |
| [`tools/`](tools) | Code that runs on the robot |
| [`firmware/`](firmware) | ESP32 firmware for the servo bus |
| [`calibration/`](calibration) | Servo zero positions and joint limits |
| [`simulation/`](simulation) | MuJoCo model of the robot |
| [`training/`](training) | Training gaits in simulation |
| [`bam_data/`](bam_data) | Servo measurements used for the simulation |
| [`docs/`](docs) | Guides and details |

## Start here

- **Build it:** [build guide](docs/build-guide.md), [print list](print/print_bom.csv) and [hardware list](docs/hardware-bom.csv)
- **Run the robot:** [robot software](docs/robot-software.md)
- **Run the simulation:** [setup](docs/another-computer.md), then the [simulation guide](docs/simulation.md)
- **CAD in Onshape:** [assembly](https://cad.onshape.com/documents/88edbeda4232642329938c14/w/19f5435855c2974f02fa7c68/e/916e6d95108202647e946643)

## Team

Made by the ARACHNE-18 team at maakleerplek.

The servo model uses [BAM](https://github.com/Rhoban/bam) and the simulation uses [MuJoCo](https://github.com/google-deepmind/mujoco); see [third-party notices](THIRD_PARTY_NOTICES.md). No license has been chosen for the project yet.
