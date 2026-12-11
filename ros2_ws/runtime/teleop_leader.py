"""Pure teleoperation leader process (runs in the lekiwi_act / Python 3.12 environment).

Reads the SO-101 leader arm joint angles via LeRobot's SO101Leader and publishes them
over ZMQ PUSH to a local port consumed by teleop_ros_bridge.py (Python 3.10 + rclpy).

This process deliberately does NOT import rclpy, because the leader arm reading
(lerobot) and ROS (rclpy) live in incompatible Python environments (3.12 vs 3.10).
ZMQ is the neutral bridge between the two.

Usage:
    source ~/miniconda3/etc/profile.d/conda.sh && conda activate lekiwi_act
    python teleop_leader.py --config /path/to/runtime.json
"""

import argparse
import json
import time
from pathlib import Path

import zmq


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Path to runtime.json")
    parser.add_argument("--port", type=int, default=5590, help="ZMQ PUSH port (must match teleop_ros_bridge.py)")
    parser.add_argument("--rate", type=float, default=30.0, help="Publish rate in Hz")
    args = parser.parse_args()

    cfg = json.loads(Path(args.config).read_text())

    # Import LeRobot lazily so this module can be read by the ROS env without pulling lerobot.
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    leader = SO101Leader(
        SO101LeaderConfig(
            port=cfg["leader_port"],
            id=cfg["leader_id"],
            use_degrees=True,
        )
    )
    # connect(calibrate=False): we already have a calibration file; do not re-home the arm.
    leader.connect(calibrate=False)
    if not leader.is_calibrated:
        leader.disconnect()
        raise SystemExit("Leader calibration missing or mismatched. Calibrate the SO-101 leader first.")

    # NOTE: the leader is a passive teleoperation arm; disable torque so the human moves it freely.
    # SOLeader.configure() already disables torque and sets position mode.

    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUSH)
    sock.setsockopt(zmq.LINGER, 0)
    # CONFLATE keeps only the latest message: teleoperation only needs the newest angle.
    # This prevents the PUSH send queue from ever filling up and raising zmq.Again.
    sock.setsockopt(zmq.CONFLATE, 1)
    sock.setsockopt(zmq.SNDHWM, 1)
    sock.bind(f"tcp://127.0.0.1:{args.port}")

    period = 1.0 / args.rate
    print(f"Leader reader ready on port {args.port}; reading {cfg['leader_port']} (id={cfg['leader_id']}). "
          f"Press Ctrl+C to stop.", flush=True)

    try:
        while True:
            t0 = time.perf_counter()
            try:
                action = leader.get_action()  # {"shoulder_pan.pos": ..., "gripper.pos": ...} in degrees
            except Exception as e:
                print(f"Read error: {e}", flush=True)
                time.sleep(0.05)
                continue
            # action keys look like "shoulder_pan.pos"; send degrees + gripper (0..100) as-is.
            msg = json.dumps(action).encode("utf-8")
            try:
                sock.send(msg)
            except zmq.Again:
                # CONFLATE means this should not happen; ignore and retry next cycle.
                pass
            dt = time.perf_counter() - t0
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        print("Stopping leader reader.", flush=True)
    finally:
        sock.close()
        ctx.term()
        leader.disconnect()


if __name__ == "__main__":
    main()
