import zmq

from lekiwi_ros2_bridge.freshness import command_packet, unpack_command
from lekiwi_ros2_bridge.transport import Transport


def pair(context, name):
    sender = context.socket(zmq.PUSH)
    receiver = context.socket(zmq.PULL)
    receiver.bind(f"inproc://{name}")
    sender.connect(f"inproc://{name}")
    return sender, receiver


def test_multipart_observation_command_and_selected_relay():
    context = zmq.Context()
    try:
        transport = object.__new__(Transport)
        transport.command, host_commands = pair(context, "host-cmd")
        host_observations, transport.observation = pair(context, "host-obs")
        record_commands, record_relay = pair(context, "record-cmd")
        record_observation_relay, record_observations = pair(context, "record-obs")
        transport.relays = {"record": (record_relay, record_observation_relay)}

        frames = [b'{"_cams":["front"]}', b"example-jpeg"]
        host_observations.send_multipart(frames)
        assert transport.receive_observation(timeout_ms=500) == frames

        assert transport.send_action({"x.vel": 0.1})
        assert host_commands.poll(500)
        assert unpack_command(host_commands.recv_json(), 0.3)[0] == {"x.vel": 0.1}

        packet = command_packet({"x.vel": 0.2})
        record_commands.send_json(packet)
        assert record_relay.poll(500)
        meta = packet["_lekiwi"]
        assert transport.external_commands() == [
            ("record", packet["action"], meta["sampled_at"], meta["expires_at"], None)
        ]

        assert transport.relay_observation("record", frames)
        assert record_observations.poll(500)
        assert record_observations.recv_multipart() == frames

        record_commands.send_json(command_packet({"x.vel": 0.3}))
        assert record_relay.poll(500)
        transport.flush_commands()
        assert transport.external_commands() == []
    finally:
        context.destroy(linger=0)
