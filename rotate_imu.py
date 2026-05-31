#!/usr/bin/env python3
import argparse
import time
from threading import Thread

import rclpy
from rclpy.executors import MultiThreadedExecutor

from detect.imu import ImuReader
from lcmt.robot_control_cmd_lcmt import robot_control_cmd_lcmt
from runner import Cyberdog_Runner


def parse_args():
    parser = argparse.ArgumentParser(description="Rotate in place and print IMU data.")
    parser.add_argument("--angle", type=float, default=None, help="Target yaw in degrees (absolute).")
    parser.add_argument("--kp", type=float, default=1.0)
    parser.add_argument("--kd", type=float, default=0.2)
    parser.add_argument("--max-rate", type=float, default=0.6)
    parser.add_argument("--min-rate", type=float, default=0.05)
    parser.add_argument("--tolerance-deg", type=float, default=1.0)
    parser.add_argument("--stop-rate", type=float, default=0.05)
    parser.add_argument("--spin-rate", type=float, default=0.6)
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--timeout", type=float, default=20.0)
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()

    runner = Cyberdog_Runner()
    msg = robot_control_cmd_lcmt()

    # Stand and prepare
    msg.mode = 12
    msg.gait_id = 0
    msg.step_height[0] = 0.06
    msg.step_height[1] = 0.06
    msg.life_count = 1
    runner.send_cmd(msg)
    time.sleep(1.0)

    # Slow trot / continuous gait
    msg.mode = 11
    msg.gait_id = 27
    msg.life_count = (msg.life_count + 1) % 127

    imu = ImuReader()
    executor = MultiThreadedExecutor()
    executor.add_node(imu)

    spin_thread = Thread(target=executor.spin)
    spin_thread.start()

    loop_dt = 1.0 / max(1.0, args.rate_hz)

    def send_vel(vx, vy, vyaw):
        msg.vel_des = [vx, vy, vyaw]
        msg.life_count = (msg.life_count + 1) % 127
        runner.send_cmd(msg)

    def print_imu():
        yaw_deg = imu.get_yaw_deg()
        yaw_text = "n/a" if yaw_deg is None else "{:.1f}".format(yaw_deg)
        ang_vel_z = imu.get_angular_velocity()[2]
        lin_acc = imu.get_linear_acceleration()
        print(
            "yaw_deg={} ang_vel_z={:.3f} lin_acc=({:.2f},{:.2f},{:.2f})".format(
                yaw_text, ang_vel_z, lin_acc[0], lin_acc[1], lin_acc[2]
            )
        )

    try:
        if args.angle is None:
            while True:
                send_vel(0.0, 0.0, args.spin_rate)
                print_imu()
                time.sleep(loop_dt)
        else:
            start_time = time.time()
            while time.time() - start_time < args.timeout:
                vyaw = imu.turn_to(
                    args.angle,
                    kp=args.kp,
                    kd=args.kd,
                    max_rate=args.max_rate,
                    min_rate=args.min_rate,
                    tolerance_deg=args.tolerance_deg,
                    stop_rate=args.stop_rate,
                )
                if vyaw is None:
                    send_vel(0.0, 0.0, 0.0)
                    print_imu()
                    time.sleep(loop_dt)
                    continue
                send_vel(0.0, 0.0, vyaw)
                print_imu()
                if vyaw == 0.0:
                    break
                time.sleep(loop_dt)
            else:
                imu.set_target_yaw(None)
            send_vel(0.0, 0.0, 0.0)
    except KeyboardInterrupt:
        pass
    finally:
        msg.mode = 12
        msg.gait_id = 0
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count = (msg.life_count + 1) % 127
        runner.send_cmd(msg)

        executor.shutdown()
        spin_thread.join()
        imu.destroy_node()
        rclpy.shutdown()
        runner.stop()


if __name__ == "__main__":
    main()
