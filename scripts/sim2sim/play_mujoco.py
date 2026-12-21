# Copyright (c) 2025, The Berkeley Humanoid Lite Project Developers.


import argparse
import json
from pathlib import Path
import sys

# Resolve local packages from this checkout, including after moving the project.
WORKSPACE = Path(__file__).resolve().parents[2]
for package in ("berkeley_humanoid_lite", "berkeley_humanoid_lite_lowlevel"):
    sys.path.insert(0, str(WORKSPACE / "source" / package))

import numpy as np
from omegaconf import OmegaConf
import torch

from berkeley_humanoid_lite_lowlevel.policy.rl_controller import RlController
from berkeley_humanoid_lite.environments import MujocoSimulator


# Main execution block
def main():
    """Main execution function for the MuJoCo simulation environment."""
    parser = argparse.ArgumentParser(description="Run a pretrained policy in MuJoCo")
    parser.add_argument("--config", default="configs/policy_humanoid.yaml")
    parser.add_argument("--headless", action="store_true", help="Run without opening a viewer")
    parser.add_argument("--duration", type=float, help="Stop after this many simulated seconds")
    parser.add_argument("--velocity", nargs=3, type=float, metavar=("VX", "VY", "YAW"),
                        help="Initial velocity command in m/s, m/s, and rad/s; use keyboard control")
    args = parser.parse_args()
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be a positive finite number")
    if args.velocity is not None and not np.isfinite(args.velocity).all():
        parser.error("--velocity values must be finite")

    config_path = Path(args.config).expanduser()
    if not config_path.is_absolute():
        config_path = WORKSPACE / config_path
    cfg = OmegaConf.load(config_path)
    checkpoint = Path(cfg.policy_checkpoint_path)
    if not checkpoint.is_absolute():
        cfg.policy_checkpoint_path = str(WORKSPACE / checkpoint)
    print("Loading config file from", config_path)

    # Initialize environment
    robot = MujocoSimulator(cfg, headless=args.headless, use_gamepad=args.velocity is None)
    try:
        if args.velocity is not None:
            vx, vy, yaw = args.velocity
            robot.command_controller.commands.update(velocity_x=vx, velocity_y=vy * 2, velocity_yaw=yaw)
        obs = robot.reset()
        controller = RlController(cfg)
        controller.load_policy()
        default_actions = np.array(cfg.default_joint_positions, dtype=np.float32)[cfg.action_indices]
        initial_position = robot.mj_data.qpos[:3].copy()
        height_range = [float(initial_position[2]), float(initial_position[2])]
        max_steps = None if args.duration is None else int(np.ceil(args.duration / cfg.policy_dt))
        status_steps = max(1, int(round(2.0 / cfg.policy_dt)))

        while robot.mj_viewer is None or robot.mj_viewer.is_running():
            if max_steps is not None and robot.n_steps >= max_steps:
                break
            actions = controller.update(obs.numpy())
            if actions is None:
                actions = default_actions
            if not np.isfinite(actions).all():
                raise RuntimeError("Policy produced non-finite actions")
            obs = robot.step(torch.tensor(actions))
            if not torch.isfinite(obs).all() or not np.isfinite(robot.mj_data.qpos).all():
                raise RuntimeError("Simulation produced non-finite state")
            height = float(robot.mj_data.qpos[2])
            height_range = [min(height_range[0], height), max(height_range[1], height)]
            if robot.n_steps % status_steps == 0:
                print("Simulation status:", json.dumps({
                    "simulated_seconds": float(robot.mj_data.time),
                    "command_velocity": obs[-3:].tolist(),
                    "base_position": robot.mj_data.qpos[:3].tolist(),
                    "horizontal_speed": float(np.linalg.norm(robot.mj_data.qvel[:2])),
                }))

        print("Simulation summary:", json.dumps({
            "steps": robot.n_steps,
            "simulated_seconds": robot.n_steps * cfg.policy_dt,
            "initial_base_position": initial_position.tolist(),
            "final_base_position": robot.mj_data.qpos[:3].tolist(),
            "base_height_range": height_range,
        }))
    except KeyboardInterrupt:
        print("Simulation interrupted")
    finally:
        robot.close()


if __name__ == "__main__":
    main()
