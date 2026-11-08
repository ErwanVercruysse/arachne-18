# ARACHNE 18 — context for Claude Code (handoff from a cloud session)

Six-legged robot, 18 Feetech STS3215 12 V servos, Raspberry Pi 4 + MPU6050 IMU. Design by Tom Michiels (v4 parts),
built by Kobe (KVR-CIBER fork), this fork: ErwanVercruysse/arachne-18, branch `claude/self-walking`.
Owner talks Dutch/English, casually; robot-facing messages in the code are Dutch, code comments English.
Nothing below has been tried on the real robot yet: all results are simulation.

## What exists (all on `claude/self-walking`)
- **Self-walking**: `tools/policy_walk.py` runs the gait policy live on the Pi at 50 Hz, closed loop on the IMU
  (`tools/terrain_gait.py`: policy from `training/gait.py` + levelling + rough-ground mode + fall stop).
  Default policy `training/policies/terrain_dr.json` (CEM-trained on randomized terrain with pushes,
  `training/train_terrain.py`). Gamepad R3 / cockpit "Zelf lopen". Guide: `docs/self-walking.md`.
- **Fall guard** `tools/fall_guard.py` (inside `tools/live_twin.py`): free fall -> soft brace, tip-over -> limp.
- **Grab** `tools/grab.py`: four-leg stance, pick up 12-15 cm objects with L1/L6. Test: `training/grab_test.py`.
- **v4 robot** merged from Tom-Michiels/arachne-18 (62 mm coxa, hip -6.95 mm, TPU shoe); leg geometry comes
  from `simulation/joint_map.json`.
- **Measured servo model** `simulation/bam_sts3215_12v_measured_m6.json` (BAM M6 fit to the pendulum logs in
  `bam_data/identify/raw`; 6.8 deg held-out error vs 11.6 for the datasheet model). Default everywhere.
  Notes: `docs/bam-model.md`, `simulation/bam_12v_measured_report.json`.

## In progress: neural residual policy (PPO)
- `training/rl_env.py`: gymnasium env. The network adds up to +-0.25 rad (low-passed, 0.5/step) to the gait's
  18 joint targets every 20 ms. Obs (65): IMU gravity+gyro, joint angle errors and speeds, last action,
  command, gait phase. Fast physics: MuJoCo position servos fitted to the measured BAM model, 8 terrains,
  randomized friction/payload/servo gain+torque/voltage/latency/IMU noise, 8-25 N shoves.
- `training/train_rl.py`: SB3 PPO (8 envs, n_steps 1024, [128,128] tanh), exports plain-numpy `policy.npz`.
  `--check X.npz` = 24 held-out episodes in the FULL BAM simulator, gait alone vs gait + network.
- Checkpoint at 16 M steps: `training/checkpoints/rl_16M/` (ppo.zip to resume, policy.npz to check).
- Full-BAM check so far (score higher = better, dominated by jerk penalties; falls; speed kept):
  gait alone -19.2, 0/24, 84 % | net 5 M -42.6, 0/24, 91 % | 11 M -33.3, 0/24, 91 % | 16 M -29.6, 0/24, 89 %.
  The net tracks speed better but is still jerkier than the gait alone; it is NOT deployed.

## Next steps (on the Mac)
1. Setup (Python 3.12):
   `python3.12 -m venv .venv && source .venv/bin/activate && pip install -r simulation/requirements.txt torch stable-baselines3 gymnasium scipy pyserial`
2. Resume: `cd training && python train_rl.py --steps 40000000 --envs 8 --resume checkpoints/rl_16M/ppo.zip`
   (writes `training/runs/rl/`, checkpoint + policy.npz every 250 k steps; M1 Pro: use --envs 8-10).
3. Check: `python train_rl.py --check runs/rl/policy.npz --workers 6`. Deploy only if it beats "gait alone"
   on score with 0 falls. If still jerky: raise the action-rate penalty or SMOOTH in `rl_env.py`, or add a
   target-jerk term to the reward, then continue training.
4. Deploying the net on the robot is not wired yet: `policy_walk.py` would need joint speeds (finite
   difference of /sync ticks) and the `train_rl.Numpy` MLP; mirror `train_rl.controller()`.

## Open hardware issues
- `calibration/twin_map.json` was made with the pre-v4 model: on a v4 robot the hip neutral differs 5 deg and
  the straight-leg knee ~8 deg. Re-check zeros on the robot before trusting the twin/self-walking poses.
- L1 knee measured range (110 ticks below zero vs 240-280 for other knees) looks mis-measured.
- IMU must be aligned once on the Pi: `tools/imu_align.py` (level table), then restart arachne-twin.

## Running things
- Tests: `python -m unittest discover -s training -p 'test_*.py'` (24 tests).
- Twin + browser sim (no robot needed): `python tools/live_twin.py` -> http://localhost:5870/sim
  (only needs mujoco numpy pyserial; on Windows works too).
- Terrain checks: `training/terrain_adapt.py`, `training/train_terrain.py --assess ...`, `training/fall_test.py`.
