import time
import mujoco
import mujoco.viewer
import numpy as np
import torch
import math

from utils.keyboard_controller import KeyboardController
from utils.easy_math import get_gravity_orientation

from scipy.spatial.transform import Rotation as R
from collections import deque

Command_Generator = KeyboardController(max_vel = 1)
Command_Generator.start_listening()

def pd_control(kps, target_q, q, kds, target_dq, dq):
    """Calculates torques from position commands with customizable limits"""
    output = (target_q - q) * kps + (target_dq - dq) * kds
    return output

def reparameterise(mean, logvar):
    var = torch.exp(logvar * 0.5)
    code_temp = torch.randn_like(var)
    code = mean + var * code_temp
    return code

class Sim2simCfg:
    actor_path = "../policies/dreamwaq/g2wDWAQ/actor_dwaq.pt"
    encoder_path = "../policies/dreamwaq/g2wDWAQ/encoder_dwaq.pt"
    latent_mu_path = "../policies/dreamwaq/g2wDWAQ/latent_mu_dwaq.pt"
    latent_var_path = "../policies/dreamwaq/g2wDWAQ/latent_var_dwaq.pt"
    vel_mu_path = "../policies/dreamwaq/g2wDWAQ/vel_mu_dwaq.pt"
    vel_var_path = "../policies/dreamwaq/g2wDWAQ/vel_var_dwaq.pt"

    actor = torch.jit.load(actor_path)
    encoder = torch.jit.load(encoder_path)
    latent_mu = torch.jit.load(latent_mu_path)
    latent_var = torch.jit.load(latent_var_path)
    vel_mu = torch.jit.load(vel_mu_path)
    vel_var = torch.jit.load(vel_var_path)

    class sim_config:
        mujoco_model_path = "../robotics/go2w/scene_terrain.xml"
        dt = 0.005
        decimation = 4

    class robot_config:
        base_kp = 50.0
        base_kd = 1
        wheel_kd = 0.5
        kps = np.array([base_kp, base_kp, base_kp, 0.0, base_kp, base_kp, base_kp, 0.0,
                        base_kp, base_kp, base_kp, 0.0, base_kp, base_kp, base_kp, 0.0])
        kds = np.array([base_kd, base_kd, base_kd, wheel_kd, base_kd, base_kd, base_kd, wheel_kd,
                        base_kd, base_kd, base_kd, wheel_kd, base_kd, base_kd, base_kd, wheel_kd])
        hip_pos = 0.0
        thigh_pos = 0.8
        calf_pos = -1.5
        wheel_pos = 0.0

        default_angles = np.array([hip_pos, thigh_pos, calf_pos, wheel_pos,
                                   hip_pos, thigh_pos, calf_pos, wheel_pos,
                                   hip_pos, thigh_pos, calf_pos, wheel_pos,
                                   hip_pos, thigh_pos, calf_pos, wheel_pos])

    class env:
        num_actions = 16
        frame_stack = 5
        num_single_obs = 73
        num_observations = num_single_obs * frame_stack

    class control:
        pos_scale = 0.25
        vel_scale = 10
        action_scale = np.array([pos_scale, pos_scale, pos_scale, vel_scale,
                                 pos_scale, pos_scale, pos_scale, vel_scale,
                                 pos_scale, pos_scale, pos_scale, vel_scale,
                                 pos_scale, pos_scale, pos_scale, vel_scale])
        decimation = 4

    class normalization:
        class obs_scales:
            lin_vel = 2.0
            ang_vel = 0.25
            dof_pos = 1.0
            dof_vel = 0.05
            height_measurements = 5.0
            quat = 1.
        clip_observations = 100.
        clip_actions = 100.


def run_mujoco(cfg: Sim2simCfg):
    counter = 0
    model = mujoco.MjModel.from_xml_path(cfg.sim_config.mujoco_model_path)
    data = mujoco.MjData(model)
    model.opt.timestep = cfg.sim_config.dt
    mujoco.mj_step(model, data)
    action = np.zeros((cfg.env.num_actions), dtype=np.double)
    target_q = np.zeros(16, dtype=np.double)
    target_vel = np.zeros(16, dtype=np.double)

    obs = np.zeros(cfg.env.num_single_obs, dtype=np.float32)
    obs_hist_buf = np.zeros(cfg.env.num_observations, dtype=np.float32)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start_0 = time.time()

        while viewer.is_running() and time.time() - start_0 < 0.2:
            mujoco.mj_step(model, data)
            counter += 1
            viewer.sync()
            time_until_next_step = model.opt.timestep - (time.time() - start_0)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)

        while viewer.is_running() and time.time() - start_0 < 1.0:
            mujoco.mj_step(model, data)
            counter += 1

            tau = pd_control(cfg.robot_config.kps, cfg.robot_config.default_angles, data.qpos[7:], cfg.robot_config.kds, np.zeros(16), data.qvel[6:])
            data.ctrl = tau

            viewer.sync()
            time_until_next_step = model.opt.timestep - (time.time() - start_0)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)

        count_lowlevel = 1
        start_1 = time.time()
        start = time.time()
        while viewer.is_running() and time.time() - start < 500:

            xyz_vel = data.qvel[0:3].astype(np.double)


            cmd = Command_Generator.get_velocities()
            quat = data.qpos[3:7]
            omega = data.qvel[3:6]
            qj = data.qpos[7:]
            dqj = data.qvel[6:]

            if count_lowlevel % cfg.sim_config.decimation == 0:
                err_pos = qj - cfg.robot_config.default_angles
                err_pos[[3, 7, 11, 15]] = 0.0
                qj_obs = qj.copy()
                qj_obs[[3, 7, 11, 15]] = 0.0

                obs[:3] = omega
                obs[3:6] = get_gravity_orientation(quat)
                obs[6:9] = cmd * np.array([2.0, 2.0, 1.0])
                obs[9:9+16] = err_pos
                obs[9+16:9+16*2] = dqj * cfg.normalization.obs_scales.dof_vel
                obs[9+16*2:9+16*3] = qj_obs
                obs[9+16*3:9+16*4] = action

                obs_hist_buf = obs_hist_buf[73:]
                obs_hist_buf = np.concatenate((obs_hist_buf, obs), axis=-1)

                tmp = torch.from_numpy(obs_hist_buf)
                h = cfg.encoder(tmp)
                vel_mu = cfg.vel_mu(h)
                vel_var = cfg.vel_var(h)
                latent_mu = cfg.latent_mu(h)
                latent_var = cfg.latent_var(h)
                vel = reparameterise(vel_mu, vel_var)
                latent = reparameterise(latent_mu, latent_var)

                code = torch.cat((vel, latent), dim=-1)
                current_obs = torch.from_numpy(obs)
                obs_all = torch.cat((code, current_obs), dim=-1)

                action = cfg.actor(obs_all).detach().numpy().squeeze()
                target_q = cfg.robot_config.default_angles + action * cfg.control.action_scale
                target_q[[3, 7, 11, 15]] = 0.0
                target_vel = cfg.robot_config.default_angles + action * cfg.control.action_scale
                target_vel[[0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14]] = 0.0

            tau = pd_control(cfg.robot_config.kps, target_q, qj,
                             cfg.robot_config.kds, target_vel, dqj)


            data.ctrl = tau
            mujoco.mj_step(model, data)
            current_time = time.time()
            elapsed = current_time - start_1

            sleep_time = cfg.sim_config.dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
            start_1 = current_time
            count_lowlevel += 1
            viewer.sync()

if __name__ == '__main__':
    cfg = Sim2simCfg()
    run_mujoco(cfg)