# Biped walking policy v1

Originally trained as run "v9" (internal name in `config/`, `logs/` and the experiment folder); renamed v1 for this repo.

Trained 2026-11-29, resumed from an earlier run, 6699 total iterations, forward command 0.18 to 0.36 m/s, flat ground.
End of run: episode length 749/750, error_vel_xy 0.048 m/s, error_vel_yaw 0.10 rad/s, feet_air_time 0.43, step_alternation +0.47.
Known flaw: about 2 cm left/right reach asymmetry.

| Path | Contents |
| --- | --- |
| `policy/model_6698.pt` | RSL-RL checkpoint (resume training, or play with `play_biped.py --checkpoint <path>`) |
| `policy/policy.pt` | TorchScript export of the actor |
| `policy/policy.onnx` and `.onnx.data` | ONNX export (keep the `.data` file next to the `.onnx`) |
| `weights/` | Actor weights as `v1_actor_weights.npz` and CSV; `run_policy_numpy.py` runs them with numpy only |
| `config/env.yaml`, `agent.yaml` | Exact environment, reward and PPO settings as trained |
| `robot/robot_sim.urdf` | Cleaned simulation URDF (meshes expected in `assets/`) |
| `robot/robot.urdf` | Original Onshape export |
| `logs/train_v1_log.txt` | Training log, UTF-8 |

Network: 42 -> 256 -> 128 -> 64 -> 10, ELU, input normalizer, 52,810 weights and biases.
Output is scaled by 0.25 and added to the standing pose. Normalization is (obs - mean) / (std + 0.01).

Real-robot note: observation 0-2 is base linear velocity, which the real robot has no sensor for.
It needs a state estimate, or a policy retrained without it.
