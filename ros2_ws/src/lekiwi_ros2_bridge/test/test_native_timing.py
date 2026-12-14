import json
import time
from threading import Event
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import zmq

from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig
from lerobot.robots.lekiwi import LeKiwi, LeKiwiClient, LeKiwiClientConfig, freshness
from lerobot.robots.lekiwi.lekiwi_client import ARM_KEYS, BASE_KEYS
from lerobot.robots.lekiwi.lekiwi_host import ObservationEncoder
from lerobot.utils.constants import ACTION, OBS_STATE
from lerobot.utils.errors import DeviceNotConnectedError


BOOT_ID = "620e463c-ff1c-49b6-bc14-1c26a07873f5"
IMAGE = np.full((8, 8, 3), 64, dtype=np.uint8)
STATE = dict.fromkeys(ARM_KEYS, 20.0) | dict.fromkeys(BASE_KEYS, 0.0)


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    monkeypatch.setattr(freshness, "CLOCK_ID", BOOT_ID)
    return now


def verify_test_clock(monkeypatch):
    from lerobot.robots.lekiwi import timing

    monkeypatch.setattr(timing, "CLOCK_KIND", "linux_boot_id")


def make_client(tmp_path, camera_names=("wrist",)):
    cameras = {name: OpenCVCameraConfig(0, width=8, height=8, fps=30) for name in camera_names}
    client = LeKiwiClient(
        LeKiwiClientConfig(remote_ip="127.0.0.1", cameras=cameras, calibration_dir=tmp_path, arm_only=True)
    )
    client._is_connected = True
    return client


def observation_frames(start, *, value=20.0, timed=True):
    camera = {"retrieve_start_s": start, "retrieve_end_s": start + 0.001}
    meta = freshness.stamp(start)
    if timed:
        meta["timing"] = {
            "version": 1, "clock_domain": BOOT_ID, "clock_kind": "linux_boot_id",
            "arm": {"read_start_s": start + 0.002, "read_end_s": start + 0.003},
            "cameras": {"wrist": camera},
        }
    return [
        json.dumps(STATE | {"arm_gripper.pos": value, "_cams": ["wrist"], "_lekiwi": meta}).encode(),
        cv2.imencode(".jpg", IMAGE)[1].tobytes(),
    ]


def test_camera_interval_brackets_retrieve_and_excludes_postprocessing(monkeypatch, clock):
    camera = OpenCVCamera(OpenCVCameraConfig(0, width=8, height=8))
    camera.thread = SimpleNamespace(is_alive=lambda: True)
    camera.stop_event = Event()
    camera.new_frame_event = SimpleNamespace(set=camera.stop_event.set)

    def grab():
        clock[0] = 100.01
        return True

    def retrieve():
        clock[0] = 100.02
        return True, IMAGE

    def postprocess(image):
        clock[0] = 100.03
        return image

    camera.videocapture = SimpleNamespace(grab=grab, retrieve=retrieve)
    monkeypatch.setattr(camera, "_postprocess_image", postprocess)
    camera._read_loop()
    frame, interval = camera.read_latest_with_timing()
    assert frame is IMAGE
    assert interval == {"retrieve_start_s": 100.01, "retrieve_end_s": 100.02}
    legacy_frame, legacy_time = camera.read_latest_with_timestamp()
    assert legacy_frame is frame
    assert legacy_time == 100.03


def test_arm_interval_only_brackets_position_sync_read(clock):
    robot = object.__new__(LeKiwi)
    robot.id = "test"
    robot.arm_motors = ("arm_gripper",)
    robot.base_motors = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
    robot.cameras = {}
    robot.config = SimpleNamespace(num_read_retries=2)

    def sync_read(register, motors, num_retry):
        assert num_retry == 2
        if register == "Present_Position":
            clock[0] = 100.01
            return {"arm_gripper": 20.0}
        assert register == "Present_Velocity"
        clock[0] = 100.03
        return dict.fromkeys(motors, 0)

    robot.bus = SimpleNamespace(is_connected=True, sync_read=sync_read)
    robot._wheel_raw_to_body = lambda *_: dict.fromkeys(BASE_KEYS, 0.0)
    state, timing = robot.get_observation_with_timing(include_cameras=False)
    assert state == {"arm_gripper.pos": 20.0} | dict.fromkeys(BASE_KEYS, 0.0)
    assert timing["arm"] == {"read_start_s": 100.0, "read_end_s": 100.01}
    assert timing["cameras"] == {}


def test_encoder_preserves_each_camera_interval_and_oldest_watermark(monkeypatch, clock):
    from lerobot.robots.lekiwi.timing import observation_timing

    verify_test_clock(monkeypatch)
    front = {"retrieve_start_s": 99.97, "retrieve_end_s": 99.98}
    wrist = {"retrieve_start_s": 99.95, "retrieve_end_s": 99.96}
    dims = {"height": 8, "width": 8}
    encoder = ObservationEncoder({
        "front": SimpleNamespace(**dims, read_latest_with_timing=lambda _: (IMAGE, front)),
        "wrist": SimpleNamespace(**dims, read_latest_with_timing=lambda _: (IMAGE + 32, wrist)),
    }, 30, 0.5)
    arm = {"read_start_s": 99.98, "read_end_s": 99.99}
    try:
        encoder.submit(STATE | {"_lekiwi": freshness.stamp(99.98) | {"timing": observation_timing(arm, {})}})
        deadline = time.perf_counter() + 0.5
        result = None
        while result is None and time.perf_counter() < deadline:
            result = encoder.take()
            if result is None:
                time.sleep(0.002)
        assert result is not None
    finally:
        encoder.close()
    watermark, frames = result
    header = json.loads(frames[0])
    assert watermark == header["_lekiwi"]["sampled_at"] == 99.95
    assert header["_lekiwi"]["timing"] == observation_timing(arm, {"front": front, "wrist": wrist})
    for name, frame, pixel in zip(header["_cams"], frames[1:], (64, 96), strict=True):
        assert name in ("front", "wrist")
        assert cv2.imdecode(np.frombuffer(frame, dtype=np.uint8), cv2.IMREAD_COLOR)[0, 0, 0] == pixel


@pytest.mark.parametrize("fault", ["clock", "future", "missing_camera", "watermark", "jpeg"])
def test_client_rejects_partial_pairs_and_keeps_the_same_ready_time(tmp_path, monkeypatch, clock, fault):
    verify_test_clock(monkeypatch)
    client = make_client(tmp_path)
    packets = iter((observation_frames(99.95),))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets, None))
    obs, timing = client.get_observation_with_timing()
    assert obs[OBS_STATE][-1] == 20.0
    assert timing["client_ready_at_s"] == 100.0
    obs[OBS_STATE][-1] = -1.0
    obs["wrist"].fill(0)
    timing["cameras"]["wrist"]["retrieve_start_s"] = -1.0

    clock[0] = 100.06
    header_frame, jpeg = observation_frames(100.01, value=22.0)
    header = json.loads(header_frame)
    meta = header["_lekiwi"]["timing"]
    if fault == "clock":
        meta["clock_domain"] = "wrong-boot"
    elif fault == "future":
        meta["arm"]["read_end_s"] = 100.1
    elif fault == "missing_camera":
        meta["cameras"].clear()
    elif fault == "watermark":
        header["_lekiwi"]["sampled_at"] = 100.011
    else:
        jpeg = b"invalid"
    packets = iter(([json.dumps(header).encode(), jpeg],))

    obs, timing = client.get_observation_with_timing()
    assert client.last_observation_at == 99.95
    assert obs[OBS_STATE][-1] == 20.0
    assert obs["wrist"][0, 0, 0] == 64
    assert timing["cameras"]["wrist"]["retrieve_start_s"] == 99.95
    assert timing["client_ready_at_s"] == 100.0


@pytest.mark.parametrize(
    "source, endpoint, older",
    [
        ("arm", "read_start_s", 99.989),
        ("arm", "read_end_s", 99.995),
        ("wrist", "retrieve_start_s", 99.979),
        ("wrist", "retrieve_end_s", 99.985),
    ],
)
def test_client_rejects_source_regression_when_the_oldest_source_advances(
    tmp_path, monkeypatch, clock, source, endpoint, older
):
    from lerobot.robots.lekiwi.timing import observation_timing

    verify_test_clock(monkeypatch)
    client = make_client(tmp_path, ("front", "wrist"))

    def make_packet(front_start, arm_start, arm_end, value, *, regress=False):
        arm = {"read_start_s": arm_start, "read_end_s": arm_end}
        wrist = {"retrieve_start_s": 99.980, "retrieve_end_s": 99.986}
        front = {"retrieve_start_s": front_start, "retrieve_end_s": front_start + 0.005}
        if regress:
            (arm if source == "arm" else wrist)[endpoint] = older
        cameras = {"front": front, "wrist": wrist}
        meta = freshness.stamp(front_start) | {"timing": observation_timing(arm, cameras)}
        header = STATE | {"arm_gripper.pos": value, "_cams": list(cameras), "_lekiwi": meta}
        jpeg = cv2.imencode(".jpg", IMAGE + int(value))[1].tobytes()
        return [json.dumps(header).encode(), jpeg, jpeg]

    packets = iter((
        make_packet(99.95, 99.99, 99.996, 20.0),
        make_packet(99.96, 99.992, 99.997, 25.0, regress=True),
        make_packet(99.97, 99.992, 99.997, 30.0),
    ))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets))
    initial_obs, initial_timing = client.get_observation_with_timing()
    assert initial_timing["client_ready_at_s"] == 100.0

    clock[0] = 100.05
    obs, timing = client.get_observation_with_timing()
    assert client.last_observation_at == 99.95
    assert obs[OBS_STATE][-1] == initial_obs[OBS_STATE][-1] == 20.0
    assert np.array_equal(obs["front"], initial_obs["front"])
    assert timing == initial_timing

    clock[0] = 100.10
    obs, timing = client.get_observation_with_timing()
    assert client.last_observation_at == 99.97
    assert obs[OBS_STATE][-1] == 30.0
    assert timing["cameras"]["wrist"] == initial_timing["cameras"]["wrist"]
    assert timing["client_ready_at_s"] == 100.10


def test_legacy_packet_remains_available_without_fabricated_timing(tmp_path, monkeypatch, clock):
    verify_test_clock(monkeypatch)
    client = make_client(tmp_path)
    packets = iter((observation_frames(99.95, timed=False),))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets, None))
    assert client.get_observation()["arm_gripper.pos"] == 20.0
    with pytest.raises(DeviceNotConnectedError, match="timing"):
        client.get_observation_with_timing()


def test_new_legacy_packet_does_not_inherit_previous_timing(tmp_path, monkeypatch, clock):
    verify_test_clock(monkeypatch)
    client = make_client(tmp_path)
    packets = iter((observation_frames(99.94), observation_frames(99.95, value=22.0, timed=False)))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets, None))
    assert client.get_observation_with_timing()[0]["arm_gripper.pos"] == 20.0
    assert client.get_observation()["arm_gripper.pos"] == 22.0
    with pytest.raises(DeviceNotConnectedError, match="timing"):
        client.get_observation_with_timing()


def test_ordinary_client_compares_sources_by_name_when_camera_sets_differ(tmp_path, monkeypatch, clock):
    verify_test_clock(monkeypatch)
    client = make_client(tmp_path)

    def add_extra_camera(packet, name, start):
        header, jpeg = packet
        header = json.loads(header)
        header["_cams"].append(name)
        header["_lekiwi"]["timing"]["cameras"][name] = {"retrieve_start_s": start, "retrieve_end_s": start + 0.001}
        return [json.dumps(header).encode(), jpeg, jpeg]

    packets = iter((
        add_extra_camera(observation_frames(99.94), "front", 99.994),
        add_extra_camera(observation_frames(99.95, value=22.0), "rear", 99.990),
    ))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets))
    assert client.get_observation()["arm_gripper.pos"] == 20.0
    assert client.get_observation()["arm_gripper.pos"] == 22.0


def test_timed_client_rejects_an_unverified_boot_domain(tmp_path, monkeypatch, clock):
    from lerobot.robots.lekiwi import timing

    monkeypatch.setattr(timing, "CLOCK_KIND", "unverified")
    client = make_client(tmp_path)
    with pytest.raises(ValueError, match="verified Linux boot clock domain"):
        client.get_observation_with_timing()
    with pytest.raises(ValueError, match="verified Linux boot clock domain"):
        client.send_action_with_timing(dict.fromkeys(ARM_KEYS, 20.0))


def test_action_receipt_covers_successful_socket_submission(tmp_path, monkeypatch, clock):
    verify_test_clock(monkeypatch)
    client = make_client(tmp_path)
    packets = iter((observation_frames(99.95),))
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: next(packets, None))
    client.get_observation()
    fail = False

    def send_string(body, *, flags):
        assert flags == zmq.NOBLOCK
        assert json.loads(body)["action"] == STATE
        assert clock[0] == 100.0
        clock[0] = 100.005
        if fail:
            raise zmq.Again

    client.zmq_cmd_socket = SimpleNamespace(send_string=send_string)
    action, receipt = client.send_action_with_timing(dict.fromkeys(ARM_KEYS, 20.0), sampled_at=99.99)
    assert action[ACTION].shape == (6,)
    assert receipt == {
        "version": 1, "clock_kind": "linux_boot_id", "clock_domain": BOOT_ID,
        "command_sampled_at_s": 99.99, "submit_start_s": 100.0, "submit_end_s": 100.005,
    }
    fail = True
    clock[0] = 100.0
    with pytest.raises(zmq.Again):
        client.send_action_with_timing(dict.fromkeys(ARM_KEYS, 20.0), sampled_at=99.99)
