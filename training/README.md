# Training (simulation only)

Gait controllers trained in MuJoCo. Nothing here has run on the real robot yet.

## Current

- **Self-walking gait:** [`train_terrain.py`](train_terrain.py) trains the gait on random rough terrain with pushes. The result is [`policies/terrain_dr.json`](policies/terrain_dr.json). How it runs on the robot: [docs/self-walking.md](../docs/self-walking.md).
- **Neural network on top of the gait (work in progress):** [`rl_env.py`](rl_env.py) and [`train_rl.py`](train_rl.py) (PPO). Last checkpoint: [`checkpoints/rl_16M/`](checkpoints/rl_16M). It is still jerkier than the gait alone, so it is not used.

```sh
python3.12 -m venv .venv-walk
source .venv-walk/bin/activate
python -m pip install -r training/requirements.txt
python training/test_gait.py
python training/evaluate.py --policy training/policies/terrain_dr.json --command .14 0 0
```

## Older

The other files in [`policies/`](policies) (`omni`, `fast`, `sprint`, `jump`, ...) were trained on the old pre-v4 legs. They are kept for reference only. The write-ups and videos for them are in Git history (commit `9a6ca7c`).
