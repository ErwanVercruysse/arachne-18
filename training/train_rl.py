"""PPO for the neural residual policy (rl_env.py), then a check in the full BAM simulator.

    python training/train_rl.py --steps 20000000 --envs 8          # train, checkpoints in training/runs/rl/
    python training/train_rl.py --check training/runs/rl/policy.npz  # held-out episodes, full BAM, vs no residual
The deployed network is plain numpy (policy.npz): no PyTorch needed on the Pi.
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np

from gait import ROOT
OUT = ROOT/'training/runs/rl'


def export(model, path):
    pol = model.policy; layers = [l for l in pol.mlp_extractor.policy_net if hasattr(l, 'weight')] + [pol.action_net]
    np.savez(path, **{f'w{i}': l.weight.detach().numpy() for i, l in enumerate(layers)},
             **{f'b{i}': l.bias.detach().numpy() for i, l in enumerate(layers)})


class Numpy:
    """The exported actor: tanh MLP, mean action."""
    def __init__(self, path):
        z = np.load(path); n = len([k for k in z if k.startswith('w')])
        self.W = [z[f'w{i}'] for i in range(n)]; self.b = [z[f'b{i}'] for i in range(n)]

    def __call__(self, o):
        x = np.asarray(o, float)
        for W, b in zip(self.W[:-1], self.b[:-1]): x = np.tanh(W @ x + b)
        return np.clip(self.W[-1] @ x + self.b[-1], -1, 1)


def train(a):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor
    from stable_baselines3.common.callbacks import BaseCallback
    from rl_env import ArachneEnv
    torch.set_num_threads(1)
    env = VecMonitor(SubprocVecEnv([lambda k=k: ArachneEnv(terrain=k, seed=k) for k in range(a.envs)]))
    if a.resume: model = PPO.load(a.resume, env=env)
    else:
        model = PPO('MlpPolicy', env, n_steps=1024, batch_size=2048, n_epochs=5, learning_rate=3e-4, gamma=.99,
                    gae_lambda=.95, clip_range=.2, ent_coef=0., max_grad_norm=1.,
                    policy_kwargs=dict(net_arch=dict(pi=[128, 128], vf=[128, 128]), activation_fn=torch.nn.Tanh, log_std_init=-1.5),
                    verbose=0, seed=a.seed)

    class Log(BaseCallback):
        def __init__(self): super().__init__(); self.t0 = time.time(); self.last = 0
        def _on_rollout_end(self):
            buf = self.model.ep_info_buffer
            if buf and self.num_timesteps - self.last >= 250_000:
                self.last = self.num_timesteps
                print(f"{self.num_timesteps/1e6:6.2f} M steps  return {np.mean([e['r'] for e in buf]):7.1f}  "
                      f"length {np.mean([e['l'] for e in buf]):5.0f}/500  {(time.time()-self.t0)/60:5.1f} min", flush=True)
                self.model.save(OUT/'ppo'); export(self.model, OUT/'policy.npz')
        def _on_step(self): return True

    OUT.mkdir(parents=True, exist_ok=True)
    model.learn(a.steps, callback=Log(), reset_num_timesteps=not a.resume)
    model.save(OUT/'ppo'); export(model, OUT/'policy.npz'); print('saved', OUT/'policy.npz', flush=True)


def controller(net_path):
    """Factory for evaluate(controller=...): the gait plus the network, fed with emulated sensors."""
    import math, mujoco
    from terrain_adapt import SimIMU
    from rl_env import POLICY, RESIDUAL, JOINTS, SMOOTH
    sys.path.insert(0, str(ROOT/'tools')); from terrain_gait import TerrainGait
    def factory(m, d, rng):
        net = Numpy(net_path) if net_path else None
        jid = [m.joint(j).id for j in JOINTS]; qadr = m.jnt_qposadr[jid]; dadr = m.jnt_dofadr[jid]
        low, high = m.jnt_range[jid, 0], m.jnt_range[jid, 1]
        g = TerrainGait(POLICY['parameters'], low, high, **POLICY['adaptation']); imu = SimIMU(rng)
        st = dict(prev=np.zeros(18), k=0, out=None, af=np.zeros(18))
        def act(d, command, t):
            if st['k'] % 2 == 0:                                       # network at 50 Hz, like on the robot
                grav, gyro, acc = imu.read(d, .02)
                base = g.step(command, grav, gyro, .02, acc=acc)
                if net is None: st['out'] = base
                else:
                    ph = 2*math.pi*float(g.phase[0])
                    o = np.concatenate([grav, gyro*.25, (d.qpos[qadr] - g.sm[0])*4, d.qvel[dadr]*.05, st['prev'],
                                        np.asarray(command)*[7, 7, 3], [math.sin(ph), math.cos(ph)]])
                    a = net(np.clip(o, -10, 10)); st['prev'] = a
                    st['af'] = st['af'] + SMOOTH*(a - st['af'])
                    st['out'] = np.clip(base + RESIDUAL*st['af'], low, high)
            st['k'] += 1
            return st['out']
        return act
    return factory


def check(a):
    """Held-out randomized episodes (train_terrain.sample_episode, seed 999) in full BAM: gait alone vs gait + network."""
    from concurrent.futures import ProcessPoolExecutor
    from train_terrain import sample_episode
    rng = np.random.default_rng(999); eps = [sample_episode(rng, 8.) for _ in range(a.episodes)]
    res = {}
    with ProcessPoolExecutor(a.workers) as pool:
        for name, path in (('gait alone (terrain_dr)', None), ('gait + network', str(a.check))):
            out = list(pool.map(_episode, [(path, ep) for ep in eps]))
            res[name] = dict(mean=float(np.mean([o[0] for o in out])), falls=int(sum(not o[1] for o in out)),
                             speed_ratio=float(np.mean([o[2] for o in out if o[2] is not None])))
            print(f"{name:26s} score {res[name]['mean']:6.2f}  falls {res[name]['falls']}/{len(eps)}  speed kept {res[name]['speed_ratio']*100:4.0f} %", flush=True)
    (OUT/'check.json').write_text(json.dumps(dict(results=res, episodes=len(eps)), indent=1) + '\n')


def _episode(task):
    from evaluate import evaluate
    from curriculum import reward
    from rl_env import POLICY
    path, ep = task
    r = evaluate(np.array(POLICY['parameters']), ep['command'], 8., terrain=ep['terrain'], seed=ep['seed'], friction=ep['friction'],
                 payload=ep['payload'], voltage=ep['voltage'], extra_delay=ep['extra_delay'], pushes=ep['pushes'], controller=controller(path))
    c = np.asarray(ep['command'][:2]); n = np.linalg.norm(c)
    return reward(r), bool(r['passed']), (float(np.asarray(r['measured_velocity'][:2]) @ c/n**2) if n > .01 else None)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--steps', type=int, default=20_000_000); ap.add_argument('--envs', type=int, default=8)
    ap.add_argument('--seed', type=int, default=1); ap.add_argument('--resume', type=Path)
    ap.add_argument('--check', type=Path); ap.add_argument('--episodes', type=int, default=24); ap.add_argument('--workers', type=int, default=4)
    a = ap.parse_args()
    check(a) if a.check else train(a)
