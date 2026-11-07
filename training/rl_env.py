"""Gymnasium environment for a neural residual policy on top of the trained gait (tools/terrain_gait.py).

The network sees what the robot can measure (IMU gravity + gyro, 18 joint angles and speeds, its last action,
the command, the gait phase) and adds up to +-0.25 rad to the gait's 18 joint targets, every 20 ms. So it can
feel the ground through its own joints, which the hand-made adaptation cannot.

Fast physics for training: MuJoCo C with position servos fitted to the measured BAM model (stall torque, gain,
back-EMF damping, armature), 2 ms steps, visual meshes stripped. Each environment has its own terrain from
training/terrain.py. Randomized per episode: friction, payload, servo gain and torque, action latency, IMU noise,
commands, 8-25 N shoves. The full BAM model is used only to check the result (train_rl.py --check).
"""
import json, math, sys
from pathlib import Path
import numpy as np
import mujoco
import gymnasium as gym

from gait import ROOT
import terrain as T

sys.path.insert(0, str(ROOT/'tools'))
from terrain_gait import TerrainGait                                    # noqa: E402

JOINTS = [f'L{l}_{p}' for l in range(1, 7) for p in ('yaw', 'hip', 'knee')]
POLICY = json.loads((ROOT/'training/policies/terrain_dr.json').read_text())
BAM = json.loads((ROOT/'simulation/bam_sts3215_12v_measured_m6.json').read_text())
DT, SUB, RESIDUAL = .02, 10, .25
SMOOTH = .5                     # residual low-pass per 20 ms step (same on the robot)
TERRAINS = [{'kind': 'flat'}, {'kind': 'bumps', 'amplitude_m': .006, 'wavelength_m': [.1, .22]},
            {'kind': 'terraces', 'amplitude_m': .008}, {'kind': 'slope', 'slope_deg': 6.},
            {'kind': 'cobbles', 'height_m': .004, 'dome_m': .004, 'joint_depth_m': .008},
            {'kind': 'mixed', 'amplitude_m': .008, 'slope_deg': 3., 'wavelength_m': [.1, .22]},
            {'kind': 'terraces', 'amplitude_m': .012}, {'kind': 'bumps', 'amplitude_m': .009, 'wavelength_m': [.1, .2]}]


def servo_params(v=12.):
    kt, R = BAM['kt'], BAM['R']
    gain = 32*.166*BAM['error_gain_ratio']*v*kt/R                     # Nm/rad (STS3215 firmware P + motor)
    return dict(kp=gain, tmax=.97*v*kt/R, damping=BAM['friction_viscous'] + kt*kt/R, armature=BAM['armature'],
                friction=BAM['friction_base'] + BAM['load_friction_motor']*.1)


class ArachneEnv(gym.Env):
    metadata = {}

    def __init__(self, terrain=0, seed=0, episode_s=10., randomize=True):
        self.rng = np.random.default_rng(seed); self.episode_s = episode_s; self.randomize = randomize
        spec = TERRAINS[terrain % len(TERRAINS)]
        m, _ = T.make_model(spec, 1000 + terrain*17 + seed)
        m.opt.timestep = DT/SUB
        self.m, self.d = m, mujoco.MjData(m)
        self.jid = [m.joint(j).id for j in JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in self.jid]); self.dadr = np.array([m.jnt_dofadr[j] for j in self.jid])
        self.act = np.array([m.actuator(j).id for j in JOINTS])
        self.low, self.high = m.jnt_range[self.jid, 0], m.jnt_range[self.jid, 1]
        self.body = m.body('BODY').id; self.mass0 = float(m.body_mass[self.body]); self.inertia0 = m.body_inertia[self.body].copy()
        self.ground = m.geom('ground').id; self.fric0 = m.geom_friction[:, 0].copy()
        self.robot_geoms = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] > 0 and m.geom_contype[g]])
        self.feet = {m.geom(f'L{n}_foot_contact').id for n in range(1, 7)}
        a = self.act
        m.actuator_gaintype[a] = mujoco.mjtGain.mjGAIN_FIXED; m.actuator_biastype[a] = mujoco.mjtBias.mjBIAS_AFFINE
        m.actuator_forcelimited[a] = 1; m.actuator_ctrllimited[a] = 0
        self.sp = servo_params()
        m.dof_armature[self.dadr] = self.sp['armature']
        n_obs = 3 + 3 + 18 + 18 + 18 + 3 + 2
        self.observation_space = gym.spaces.Box(-10, 10, (n_obs,), np.float32)
        self.action_space = gym.spaces.Box(-1, 1, (18,), np.float32)

    # ----------------------------------------------------------------- randomization
    def _servos(self, kscale, tscale, v):
        m, a, sp = self.m, self.act, servo_params(v)
        g = sp['kp']*kscale; m.actuator_gainprm[a, 0] = g; m.actuator_biasprm[a, 1] = -g
        lim = sp['tmax']*tscale; m.actuator_forcerange[a, 0] = -lim; m.actuator_forcerange[a, 1] = lim
        m.dof_damping[self.dadr] = sp['damping']; m.dof_frictionloss[self.dadr] = sp['friction']

    def reset(self, seed=None, options=None):
        r, m, d = self.rng, self.m, self.d
        R = self.randomize
        mujoco.mj_resetDataKeyframe(m, d, 0)
        yaw = r.uniform(-math.pi, math.pi); d.qpos[3:7] = [math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
        m.geom_friction[:, 0] = self.fric0*(r.uniform(.5, 1.2)/.8 if R else 1.)
        pay = r.uniform(0, .3) if R else 0.
        m.body_mass[self.body] = self.mass0 + pay; m.body_inertia[self.body] = self.inertia0*(self.mass0 + pay)/self.mass0
        self._servos(r.uniform(.8, 1.2) if R else 1., r.uniform(.85, 1.1) if R else 1., r.uniform(11.1, 12.6) if R else 12.)
        self.latency = int(r.integers(0, 2)) if R else 0
        self.gyro_bias = r.normal(scale=.01, size=3) if R else np.zeros(3)
        self.g = TerrainGait(POLICY['parameters'], self.low, self.high, **POLICY['adaptation'])
        q0 = self.g.neutral(); d.qpos[self.qadr] = q0; self.g.reset(q_now=q0)
        d.qpos[2] += .005; mujoco.mj_forward(m, d)
        d.ctrl[self.act] = q0
        for _ in range(100): mujoco.mj_step(m, d)                       # settle 0.2 s
        self.t = 0.; self.prev_a = np.zeros(18); self.queue = [np.zeros(18)]*2; self.a_f = np.zeros(18)
        self.cmd = self._command(); self.next_cmd = r.uniform(3, 6)
        self.pushes = [(r.uniform(1.5, self.episode_s), r.uniform(.1, .2), r.uniform(8, 25), r.uniform(0, 2*math.pi))
                       for _ in range(int(r.integers(0, 4)))] if R else []
        self.gf = np.array([0., 0., -1.])
        return self._obs(), {}

    def _command(self):
        r = self.rng; u = r.uniform()
        if u < .08: return np.zeros(3)
        if u < .18: return np.array([0., 0., r.choice([-1, 1])*r.uniform(.15, .35)])
        a, v = r.uniform(0, 2*math.pi), r.uniform(.05, .14)
        return np.array([v*math.cos(a), v*math.sin(a), r.uniform(-.3, .3) if u < .4 else 0.])

    # ----------------------------------------------------------------- sensing
    def _sense(self):
        d = self.d; q = d.qpos[3:7]
        Rm = np.zeros(9); mujoco.mju_quat2Mat(Rm, q); Rm = Rm.reshape(3, 3)
        grav = Rm.T @ [0, 0, -1.]
        gyro = d.qvel[3:6] + self.gyro_bias
        if self.randomize:
            grav = grav + self.rng.normal(scale=.005, size=3); gyro = gyro + self.rng.normal(scale=.01, size=3)
        return grav/np.linalg.norm(grav), gyro, Rm

    def _obs(self):
        grav, gyro, _ = self._sense(); self.grav, self.gyro = grav, gyro
        d = self.d; q = d.qpos[self.qadr] - self.g.sm[0]; dq = d.qvel[self.dadr]
        if self.randomize: q = q + self.rng.normal(scale=.003, size=18); dq = dq + self.rng.normal(scale=.05, size=18)
        ph = 2*math.pi*float(self.g.phase[0])
        o = np.concatenate([grav, gyro*.25, q*4, dq*.05, self.prev_a, self.cmd*[7, 7, 3], [math.sin(ph), math.cos(ph)]])
        return np.clip(o, -10, 10).astype(np.float32)

    # ----------------------------------------------------------------- step
    def step(self, action):
        m, d, r = self.m, self.d, self.rng
        a = np.clip(np.asarray(action, float), -1, 1)
        self.queue.append(a); a_applied = self.queue[-1 - self.latency]; self.queue = self.queue[-3:]
        base = self.g.step(self.cmd, self.grav, self.gyro, DT)
        self.a_f = self.a_f + SMOOTH*(a_applied - self.a_f)
        target = np.clip(base + RESIDUAL*self.a_f, self.low, self.high)
        d.ctrl[self.act] = target
        d.xfrc_applied[self.body, :3] = 0
        for t0, dur, f, ang in self.pushes:
            if t0 <= self.t < t0 + dur: d.xfrc_applied[self.body, :2] += (f*math.cos(ang), f*math.sin(ang))
        for _ in range(SUB): mujoco.mj_step(m, d)
        self.t += DT
        if self.t >= self.next_cmd: self.cmd = self._command(); self.next_cmd = self.t + r.uniform(3, 6)
        _, _, Rm = self._sense()
        v = Rm.T @ d.qvel[:3]; wz = d.qvel[5]
        tilt = math.acos(max(-1., min(1., Rm[2, 2])))
        rew = (1.0*math.exp(-((v[0] - self.cmd[0])**2 + (v[1] - self.cmd[1])**2)/.0016)
               + .5*math.exp(-(wz - self.cmd[2])**2/.09)
               - 20.*tilt**2 - .1*float(d.qvel[3]**2 + d.qvel[4]**2) - 2.*v[2]**2
               - .1*float(np.sum((a - self.prev_a)**2)) - .02*float(np.sum(a**2)) + .2)
        self.prev_a = a
        fell = tilt > math.radians(35)
        if not fell:
            for c in d.contact[:d.ncon]:
                if self.ground in (c.geom1, c.geom2):
                    other = c.geom2 if c.geom1 == self.ground else c.geom1
                    if other not in self.feet and m.geom_bodyid[other] > 0: fell = True; break
        if fell: rew -= 10.
        obs = self._obs()
        return obs, float(rew), bool(fell), bool(self.t >= self.episode_s), {}
