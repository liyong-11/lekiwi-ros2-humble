"""Read, map and timestamp SO-101 targets for the local ROS relay."""

import argparse
import json
import signal
import time
from contextlib import ExitStack

from arm_mapping import ArmMapping, finite_float
from hardware_tools import load_config, make_leader
from leader_setup import connected_leader


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Path to runtime.json")
    parser.add_argument("--port", type=int, default=5590, help="Local ZMQ port")
    parser.add_argument("--rate", type=float, help="Publish rate in Hz, defaults to control_hz")
    args = parser.parse_args()

    cfg = load_config(args.config)
    mapping = ArmMapping.from_config(cfg)
    rate = finite_float(args.rate if args.rate is not None else cfg.get("control_hz", 60))
    timeout = finite_float(cfg.get("command_timeout_s", 0.3))
    if rate <= 0 or timeout <= 0:
        parser.error("control rate and command_timeout_s must be positive")

    import zmq

    leader = make_leader(cfg)
    period = 1.0 / rate
    try:
        with ExitStack() as stack:
            previous = signal.signal(signal.SIGTERM, _interrupt)
            stack.callback(signal.signal, signal.SIGTERM, previous)
            ctx = zmq.Context()
            stack.callback(ctx.term)
            sock = ctx.socket(zmq.PUSH)
            stack.callback(sock.close, linger=0)
            sock.setsockopt(zmq.CONFLATE, 1)
            sock.setsockopt(zmq.SNDHWM, 1)
            sock.bind(f"tcp://127.0.0.1:{args.port}")
            stack.enter_context(connected_leader(leader, cfg))
            print(f"Leader reader ready on port {args.port}; Ctrl+C stops sampling.", flush=True)

            while True:
                read_started = time.monotonic()
                source_time_ns = time.time_ns()
                try:
                    action = mapping.map_action(leader.get_action())
                except (OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
                    print(f"Leader sample unavailable: {error}", flush=True)
                else:
                    if time.monotonic() - read_started <= timeout:
                        packet = {"source_time_ns": source_time_ns, "action": action}
                        try:
                            sock.send_string(json.dumps(packet, allow_nan=False), flags=zmq.NOBLOCK)
                        except zmq.Again:
                            pass
                time.sleep(max(0.0, period - (time.monotonic() - read_started)))
    except KeyboardInterrupt:
        print("Stopping leader reader.", flush=True)


if __name__ == "__main__":
    main()
