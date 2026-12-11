"""Read simulator state only; no power, servo, or motion commands."""
import json
import rby1_sdk as rby


def main():
    robot = rby.create_robot("127.0.0.1:50051", "a")
    if not robot.connect():
        raise SystemExit("Simulator connection failed: 127.0.0.1:50051")
    state = robot.get_state()
    print(json.dumps({
        "address": "127.0.0.1:50051",
        "model": robot.model().model_name,
        "joint_count": len(state.position),
        "position": list(state.position),
    }, indent=2))


if __name__ == "__main__":
    main()
