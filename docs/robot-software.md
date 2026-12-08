# Robot software

Everything that runs on the robot lives in [`tools/`](../tools). The robot's Raspberry Pi 4 talks to the servos through the ESP32 board ([`firmware/`](../firmware)).

## Basics

| Script | What it does |
|---|---|
| [`calibrate.py`](../tools/calibrate.py), [`id_assistant.py`](../tools/id_assistant.py) | Set servo IDs and measure zero positions and joint limits (saved in [`calibration/`](../calibration)) |
| [`stand.py`](../tools/stand.py), [`walk.py`](../tools/walk.py), [`spin.py`](../tools/spin.py), [`dance.py`](../tools/dance.py) | Scripted moves |
| [`gamepad_robot.py`](../tools/gamepad_robot.py) | Drive with a Bluetooth gamepad, using the gaits from [`plan_gaits.py`](../tools/plan_gaits.py) |
| [`live_twin.py`](../tools/live_twin.py) | Web server on the Pi: 3D view of the real robot, plus a browser simulation at `/sim` |
| [`deploy_pi.sh`](../tools/deploy_pi.sh) | Copy the code to the Pi and restart the `arachne-twin` service |

```sh
.venv/bin/python tools/live_twin.py   # then open http://localhost:5870/sim
tools/deploy_pi.sh                    # on the robot: http://spin.local:5870
```

The browser simulation runs the same scripts against virtual servos, so you can try a move without touching the real robot.

## Not hooked up yet

- **Camera:** `live_twin.py` and the cockpit page (`tools/web/cockpit.*`) already have camera support, but no camera is mounted on the robot yet. It only switches on when it finds a camera.
- **IMU:** read by [`imu.py`](../tools/imu.py). It has to be aligned once on a level table with [`imu_align.py`](../tools/imu_align.py).
- **Self-walking controller:** [`policy_walk.py`](../tools/policy_walk.py) runs the trained gait. It has only been tested in simulation. See [self-walking](self-walking.md).

## Known issues

- [`calibration/twin_map.json`](../calibration/twin_map.json) was made with the old (pre-v4) leg model. On the v4 legs the neutral hip is about 5° off and the straight knee about 8° off, so check the zeros on the robot again.
- The measured range of the L1 knee looks wrong compared to the other knees. Measure it again.
