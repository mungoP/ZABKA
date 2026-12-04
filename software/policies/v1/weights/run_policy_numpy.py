"""Run the v1 walking policy with numpy only (no torch). Input: 42 observations, output: 10 joint offsets.

Observation order (all in the robot's own frame, as Isaac Lab defines them):
  0-2   base_lin_vel (m/s)        3-5   base_ang_vel (rad/s)     6-8   projected_gravity
  9-11  velocity command (vx, vy, wz)
  12-21 joint_pos_rel (rad, minus the standing pose)             22-31 joint_vel_rel (rad/s)
  32-41 last_action (the previous output of this function)
Joint order = the order Isaac Lab lists the robot's joints (print asset.joint_names in the sim to get it).
Target joint position = standing pose + 0.25 * output.
"""
import numpy as np

W = np.load("v1_actor_weights.npz")
elu = lambda z: np.where(z > 0, z, np.expm1(np.minimum(z, 0)))


def policy(obs):
    x = (np.asarray(obs, dtype=np.float32) - W["obs_mean"]) / (W["obs_std"] + 0.01)
    x = elu(W["layer1_weight"] @ x + W["layer1_bias"])
    x = elu(W["layer2_weight"] @ x + W["layer2_bias"])
    x = elu(W["layer3_weight"] @ x + W["layer3_bias"])
    return W["layer4_weight"] @ x + W["layer4_bias"]


if __name__ == "__main__":
    print(policy(W["obs_mean"]))
