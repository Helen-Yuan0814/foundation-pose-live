#!/usr/bin/env python3
"""Move a Franka robot to FrankaPy's built-in home joint configuration."""

import argparse
import sys


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--yes", action="store_true",
                        help="Confirm the workspace is clear and allow motion")
    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("--duration must be greater than zero")
    if not args.yes:
        print("Clear the robot workspace and keep the E-stop ready.")
        print("Rerun with --yes to permit physical motion.")
        return 2

    try:
        from frankapy import FrankaArm
        arm = FrankaArm()
        print(f"Current joints (rad): {arm.get_joints()}")
        arm.reset_joints(duration=args.duration, block=True,
                         ignore_errors=False,
                         skill_desc="Reset joints to FrankaPy home")
        print(f"Reset complete: {arm.get_joints()}")
        return 0
    except ImportError:
        print("frankapy is unavailable; activate its environment and source "
              "catkin_ws/devel/setup.bash.", file=sys.stderr)
    except Exception as exc:
        print(f"Reset failed: {exc}", file=sys.stderr)
        print("Verify that the arm is unlocked and franka-interface is running.",
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
