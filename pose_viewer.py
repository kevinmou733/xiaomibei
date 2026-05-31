#!/usr/bin/env python3
import argparse
import json
import time

from lcmt.robot_control_cmd_lcmt import robot_control_cmd_lcmt
from runner import Cyberdog_Runner


def parse_vec(text, count, name):
    parts = [p.strip() for p in text.split(",") if p.strip() != ""]
    if len(parts) != count:
        raise argparse.ArgumentTypeError(
            "{} must have {} comma-separated values".format(name, count)
        )
    return [float(p) for p in parts]


def coerce_vec(value, count, name, default):
    if value is None:
        return list(default)
    if isinstance(value, str):
        return parse_vec(value, count, name)
    if isinstance(value, (list, tuple)) and len(value) == count:
        return [float(v) for v in value]
    raise ValueError("{} must have {} values".format(name, count))


def load_sequence(path):
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    if isinstance(data, dict) and "steps" in data:
        steps = data["steps"]
    elif isinstance(data, list):
        steps = data
    else:
        raise ValueError("sequence must be a list or a dict with 'steps'")
    return steps


def parse_args():
    parser = argparse.ArgumentParser(
        description="Apply pose parameters to observe robot posture."
    )
    parser.add_argument("--mode", type=int, default=21)
    parser.add_argument("--gait-id", type=int, default=0)
    parser.add_argument("--contact", type=int, default=0)
    parser.add_argument("--value", type=int, default=0)
    parser.add_argument("--duration-ms", type=int, default=0)
    parser.add_argument("--hold", type=float, default=2.0)
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument(
        "--pos-des",
        type=lambda s: parse_vec(s, 3, "pos-des"),
        default=[0.0, 0.0, 0.235],
    )
    parser.add_argument(
        "--rpy-des",
        type=lambda s: parse_vec(s, 3, "rpy-des"),
        default=[0.0, 0.0, 0.0],
    )
    parser.add_argument(
        "--vel-des",
        type=lambda s: parse_vec(s, 3, "vel-des"),
        default=[0.0, 0.0, 0.0],
    )
    parser.add_argument(
        "--step-height",
        type=lambda s: parse_vec(s, 2, "step-height"),
        default=[0.0, 0.0],
    )
    parser.add_argument("--sequence", type=str, default=None)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--stand-seconds", type=float, default=1.0)
    return parser.parse_args()


def apply_step(runner, msg, step, defaults, rate_hz):
    msg.mode = int(step.get("mode", defaults["mode"]))
    msg.gait_id = int(step.get("gait_id", defaults["gait_id"]))
    msg.contact = int(step.get("contact", defaults["contact"]))
    msg.value = int(step.get("value", defaults["value"]))
    msg.duration = int(step.get("duration_ms", defaults["duration_ms"]))

    msg.pos_des = coerce_vec(step.get("pos_des"), 3, "pos_des", defaults["pos_des"])
    msg.rpy_des = coerce_vec(step.get("rpy_des"), 3, "rpy_des", defaults["rpy_des"])
    msg.vel_des = coerce_vec(step.get("vel_des"), 3, "vel_des", defaults["vel_des"])
    msg.step_height = coerce_vec(
        step.get("step_height"), 2, "step_height", defaults["step_height"]
    )

    hold = float(step.get("hold", defaults["hold"]))
    loop_dt = 1.0 / max(1.0, rate_hz)
    end_time = time.time() + max(0.0, hold)

    print(
        "mode={} gait_id={} hold={:.2f}s pos={} rpy={} vel={} step={}".format(
            msg.mode,
            msg.gait_id,
            hold,
            [round(v, 3) for v in msg.pos_des],
            [round(v, 3) for v in msg.rpy_des],
            [round(v, 3) for v in msg.vel_des],
            [round(v, 3) for v in msg.step_height],
        )
    )

    while time.time() < end_time:
        msg.life_count = (msg.life_count + 1) % 127
        runner.send_cmd(msg)
        time.sleep(loop_dt)


def main():
    args = parse_args()

    runner = Cyberdog_Runner()
    msg = robot_control_cmd_lcmt()

    defaults = {
        "mode": args.mode,
        "gait_id": args.gait_id,
        "contact": args.contact,
        "value": args.value,
        "duration_ms": args.duration_ms,
        "hold": args.hold,
        "pos_des": args.pos_des,
        "rpy_des": args.rpy_des,
        "vel_des": args.vel_des,
        "step_height": args.step_height,
    }

    try:
        msg.mode = 12
        msg.gait_id = 0
        msg.step_height = [0.06, 0.06]
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count = 1
        runner.send_cmd(msg)
        time.sleep(max(0.0, args.stand_seconds))

        if args.sequence:
            steps = load_sequence(args.sequence)
        else:
            steps = [
                {
                    "mode": args.mode,
                    "gait_id": args.gait_id,
                    "contact": args.contact,
                    "value": args.value,
                    "duration_ms": args.duration_ms,
                    "hold": args.hold,
                    "pos_des": args.pos_des,
                    "rpy_des": args.rpy_des,
                    "vel_des": args.vel_des,
                    "step_height": args.step_height,
                }
            ]

        for _ in range(max(1, args.repeat)):
            for step in steps:
                apply_step(runner, msg, step, defaults, args.rate_hz)

    except KeyboardInterrupt:
        pass
    finally:
        msg.mode = 12
        msg.gait_id = 0
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.step_height = [0.06, 0.06]
        msg.life_count = (msg.life_count + 1) % 127
        runner.send_cmd(msg)
        time.sleep(0.5)
        runner.stop()


if __name__ == "__main__":
    main()
