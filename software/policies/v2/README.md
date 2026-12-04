# Biped walking policy v2

Originally trained as run "v10" (internal name in `config/`, `logs/` and the experiment folder); renamed v2 for this repo.
Resumed from v1 (checkpoint `model_6698.pt`), 256 envs.

Saved checkpoint: `model_9000.pt` (iteration 9000). The run was stopped at iteration 9012 of 9698; nothing after that exists.
Last log numbers (iteration 9012): episode length 750/750, error_vel_xy 0.049 m/s, error_vel_yaw 0.11 rad/s,
feet_air_time 0.38, step_alternation +0.50, equal_joint_motion -0.73, equal_step_reach -0.20, bad_orientation 0.004.
Rewards versus v1: adds equal_joint_motion (-3) and equal_step_reach (-12). These cost reward, so mean reward is lower (25.5 vs 36); the gait was judged by eye in the live window.

| Path | Contents |
| --- | --- |
| `policy/model_9000.pt` | RSL-RL checkpoint (actor, critic, optimizer) |
| `weights/` | Actor weights as `v2_actor_weights.npz` and CSV; `run_policy_numpy.py` runs them with numpy only |
| `config/env.yaml`, `agent.yaml` | Exact settings of this run |
| `robot/robot_sim.urdf` | Cleaned simulation URDF |
| `robot/robot.urdf` | Original Onshape export |
| `logs/train_v2_log.txt` | Training log, UTF-8 |

No `policy.pt` or `policy.onnx` yet: Isaac Lab writes them when `play_biped.py` loads a checkpoint.

Network: 42 -> 256 -> 128 -> 64 -> 10, ELU, input normalizer, 52,810 weights and biases.
Output is scaled by 0.25 and added to the standing pose.

Real-robot note: observation 0-2 is base linear velocity, which the real robot has no sensor for.
