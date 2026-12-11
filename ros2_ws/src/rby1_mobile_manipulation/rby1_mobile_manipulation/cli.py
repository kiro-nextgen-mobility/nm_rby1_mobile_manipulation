"""Standalone runner using exactly the same controller as the ROS node."""
import argparse
import signal
from .paths import default_config_dir, default_runtime_dir
from .runtime import ControllerRuntime, RuntimeOptions


def main(argv=None):
    parser = argparse.ArgumentParser(description='RBY1 Stage 1 local simulator controller')
    parser.add_argument('--config-dir', default=default_config_dir())
    parser.add_argument('--runtime-dir', default=default_runtime_dir())
    parser.add_argument('--container-name', default='rby1-research-isaac61')
    parser.add_argument('--torso-z', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--torso-yaw', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--resume-reference', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--fixed-base', action='store_true')
    parser.add_argument('--orientation-control', action='store_true')
    parser.add_argument('--adaptive-grasp', action='store_true')
    parser.add_argument('--goal-source', choices=['scene', 'ros'], default='scene')
    args = parser.parse_args(argv)
    if args.torso_yaw and not args.torso_z:
        parser.error('--torso-yaw requires --torso-z')
    runtime = ControllerRuntime(RuntimeOptions(**vars(args)))
    previous = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        previous[signum] = signal.signal(signum, lambda *_: runtime.request_stop())
    try:
        runtime.run()
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


if __name__ == '__main__':
    main()
