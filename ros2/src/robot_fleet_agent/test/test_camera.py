"""The fleet agent's camera: decisions, rate limits and the photo worker. ROS-free.

orchadOS docs/arayuzler.md "Robot görev protokolü" › "Kamera".
"""

import hashlib
import os
import threading

import pytest

from robot_fleet_agent import camera_policy as cp
from robot_fleet_agent.camera_policy import Capture, CameraPolicy, Refuse
from robot_fleet_agent.camera_worker import CameraWorker, CaptureError, Job, jpeg_size
from robot_fleet_agent.link import split_camera
from robot_fleet_agent.protocol import PROTOCOL_DIR
from robot_fleet_agent.transport import TransportError

ROBOT = "11111111-1111-4111-8111-111111111111"
PREFIX = "33333333-3333-4333-8333-333333333333/" + ROBOT + "/"

# A minimal baseline JPEG header (SOI, then SOF0 of 64 x 36); the worker reads
# only the size, the server only the bytes.
def fake_jpeg(width=64, height=36, pad=100):
    sof = bytes([0xFF, 0xC0, 0x00, 0x11, 0x08, height >> 8, height & 0xFF, width >> 8,
                 width & 0xFF, 0x03, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1])
    return b"\xff\xd8" + sof + b"\x00" * pad + b"\xff\xd9"


def state(mission_state, order="o-1", errors=()):
    return {"mission_state": mission_state, "order_id": order, "errors": list(errors)}


# --- the policy -----------------------------------------------------------------

def test_caps_follow_the_frames_the_kit_and_the_library():
    p = CameraPolicy()
    assert p.caps(100.0) == {"front": False, "live": False, "pano360": False}
    p.front_frame(100.0)
    assert p.caps(104.0) == {"front": True, "live": False, "pano360": False}
    p.video_library(True)
    p.pano_connected(True)
    assert p.caps(104.0) == {"front": True, "live": True, "pano360": True}
    # A few seconds without a frame are black frames, not a missing camera...
    assert p.caps(100.0 + cp.FRONT_OUTAGE_S) == {"front": True, "live": True, "pano360": True}
    # ...a longer outage is: no front camera, so no live view either.
    assert p.caps(100.1 + cp.FRONT_OUTAGE_S) == {"front": False, "live": False, "pano360": True}


def test_a_request_is_handled_once_and_refused_when_the_camera_is_missing():
    p = CameraPolicy()
    p.front_frame(10.0)
    assert p.request("q1", "front", 10.0) == [Capture("front", "requested", "q1")]
    assert p.request("q1", "front", 11.0) == []
    assert p.request("q2", "pano360", 11.0) == [Refuse("q2", cp.CAMERA_UNAVAILABLE)]


def test_a_second_capture_of_the_same_kind_in_flight_is_too_soon():
    p = CameraPolicy()
    p.front_frame(10.0)
    p.request("q1", "front", 10.0)
    assert p.request("q2", "front", 10.5) == [Refuse("q2", cp.TOO_SOON)]
    p.finished("front")
    assert p.request("q3", "front", 11.0) == [Capture("front", "requested", "q3")]


def test_self_pause_takes_a_photo_but_our_pause_does_not():
    p = CameraPolicy()
    p.front_frame(0.0)
    assert p.state(state("running"), 0.0) == []
    assert p.state(state("paused"), 1.0) == [Capture("front", "self_paused", None)]
    p.finished("front")
    p.state(state("running"), 2.0)
    p.pause_applied(3.0)                          # ops' pause, or the planner's evening one
    p.front_frame(4.0)
    assert p.state(state("paused"), 4.0) == []


def test_new_error_codes_and_failed_take_a_photo():
    p = CameraPolicy()
    p.front_frame(0.0)
    p.state(state("running"), 0.0)
    assert p.state(state("running", errors=["bumper"]), 1.0) == [Capture("front", "error", None)]
    p.finished("front")
    # The same code again is not new.
    assert p.state(state("running", errors=["bumper"]), 2.0) == []


def test_at_most_one_automatic_photo_per_reason_per_two_minutes():
    p = CameraPolicy()
    taken = []
    for t in range(0, 300, 10):
        p.front_frame(float(t))
        p.state(state("running"), float(t))
        out = p.state(state("paused"), float(t) + 1)
        for c in out:
            taken.append(t)
            p.finished(c.kind)
    assert taken == [0, 120, 240]
    # Another reason has its own allowance.
    p.front_frame(300.0)
    assert p.state(state("failed"), 300.0) == [Capture("front", "error", None)]


def test_the_first_state_after_a_restart_is_only_a_baseline():
    # The agent restarted with the mission already failed (or paused, or with
    # an error code): that was before us, no photo of "now" for it.
    for first in (state("failed"), state("paused"), state("running", errors=["bumper"])):
        p = CameraPolicy()
        p.front_frame(0.0)
        assert p.state(first, 0.0) == []
    p = CameraPolicy()
    p.front_frame(0.0)
    p.state(state("failed", order="o-1"), 0.0)
    # A new order failing afterwards is news.
    assert p.state(state("failed", order="o-2"), 1.0) == [Capture("front", "error", None)]


def test_no_automatic_photo_without_a_front_camera():
    p = CameraPolicy()
    p.state(state("running"), 0.0)
    assert p.state(state("paused"), 1.0) == []


def test_split_camera_reads_the_fetch_vector_and_an_older_server():
    import json
    with open(os.path.join(PROTOCOL_DIR, "vectors", "valid", "fetch.camera_requests.json"),
              encoding="utf-8") as handle:
        fetched = json.load(handle)
    prefix, requests, problems = split_camera(fetched)
    assert prefix == fetched["snapshot_prefix"]
    assert [(r.request_id, r.kind) for r in requests] == [
        ("44444444-4444-4444-8444-444444444444", "front")]
    assert problems == []
    assert split_camera({"order": None, "commands": []}) == (None, [], [])
    _, ok, bad = split_camera({"camera_requests": [{"schema": "x"}]})
    assert ok == [] and len(bad) == 1


# --- the worker -------------------------------------------------------------------

class FakeTransport:
    def __init__(self, failures=0, exists=False):
        self.failures = failures
        self.uploads = []

    def upload_snapshot(self, path, data):
        if self.failures:
            self.failures -= 1
            raise TransportError("down", retryable=True, status=503)
        self.uploads.append((path, data))


def worker(transport, front=None, pano=None, prefix=PREFIX):
    posted, finished = [], []
    w = CameraWorker(ROBOT, transport, lambda kind, m: posted.append((kind, m)),
                     front or (lambda q: fake_jpeg()), pano or (lambda: fake_jpeg(5760, 2880)),
                     lambda: prefix, finished.append, clock=lambda: 1_700_000_000.0,
                     sleep=lambda s: None)
    return w, posted, finished


def job(kind="front", reason="requested", request_id="q1"):
    return Job(Capture(kind, reason, request_id), "o-1",
               {"lat": 37.06, "lon": 37.38, "fix": "rtk_fixed"}, 90.0)


def test_jpeg_size_reads_the_sof():
    assert jpeg_size(fake_jpeg(1280, 720)) == (1280, 720)
    assert jpeg_size(b"not a jpeg") is None


def test_a_photo_is_uploaded_by_hash_and_reported():
    t = FakeTransport()
    w, posted, _ = worker(t)
    message = w.run_job(job())
    data = fake_jpeg()
    sha = hashlib.sha256(data).hexdigest()
    assert t.uploads == [(PREFIX + sha + ".jpg", data)]
    assert posted == [("snapshot", message)]
    assert message["sha256"] == sha and message["bytes"] == len(data)
    assert (message["width"], message["height"]) == (64, 36)
    assert message["request_id"] == "q1" and message["reason"] == "requested"
    assert message["order_id"] == "o-1" and message["heading_deg"] == 90.0


def test_taken_at_is_the_capture_time_not_the_upload_time():
    clock = [1_700_000_000.0]

    class SlowTransport(FakeTransport):
        def upload_snapshot(self, path, data):
            clock[0] += 20.0                          # a slow 4G upload
            super().upload_snapshot(path, data)

    posted = []
    w = CameraWorker(ROBOT, SlowTransport(), lambda kind, m: posted.append(m),
                     lambda q: (fake_jpeg(), 1_699_999_998.5), lambda: fake_jpeg(5760, 2880),
                     lambda: PREFIX, lambda kind: None, clock=lambda: clock[0],
                     sleep=lambda s: None)
    front = w.run_job(job())
    assert front["taken_at"] == "2023-11-14T22:13:18.500Z"       # the frame's own time
    assert front["ts"] == "2023-11-14T22:13:40.000Z"
    pano = w.run_job(job(kind="pano360"))
    assert pano["taken_at"] == "2023-11-14T22:13:40.000Z"         # asked at, not uploaded at
    assert pano["ts"] == "2023-11-14T22:14:00.000Z"


def test_an_automatic_photo_has_no_request():
    w, posted, _ = worker(FakeTransport())
    message = w.run_job(job(reason="self_paused", request_id=None))
    assert message["request_id"] is None and message["reason"] == "self_paused"


def test_a_front_photo_over_512_kb_is_encoded_again_smaller():
    qualities = []

    def front(q):
        qualities.append(q)
        return fake_jpeg(pad=600_000 if q > 50 else 1000)

    w, posted, _ = worker(FakeTransport(), front=front)
    assert w.run_job(job())["bytes"] < 512 * 1024
    assert qualities == [80, 65, 50]


def test_upload_retries_then_reports_upload_failed():
    w, posted, _ = worker(FakeTransport(failures=2))
    assert w.run_job(job()) is not None
    w, posted, _ = worker(FakeTransport(failures=3))
    assert w.run_job(job()) is None
    assert [(k, m["message"], m["ok"]) for k, m in posted] == [
        ("camera_result", "upload_failed", False)]


def test_a_busy_360_camera_answers_camera_busy():
    def pano():
        raise CaptureError(cp.CAMERA_BUSY)

    w, posted, _ = worker(FakeTransport(), pano=pano)
    assert w.run_job(job(kind="pano360")) is None
    assert posted[0][1]["message"] == "camera_busy"


def test_a_failed_automatic_photo_is_only_logged():
    def front(q):
        raise CaptureError(cp.CAMERA_UNAVAILABLE)

    w, posted, _ = worker(FakeTransport(), front=front)
    assert w.run_job(job(reason="error", request_id=None)) is None
    assert posted == []


def test_the_queue_never_blocks_and_a_full_one_answers_too_soon():
    gate = threading.Event()

    def front(q):
        gate.wait(5)
        return fake_jpeg()

    w, posted, finished = worker(FakeTransport(), front=front)
    w.start()
    try:
        accepted = [w.submit(job(request_id="q%d" % i)) for i in range(8)]
        assert accepted.count(False) >= 3
        assert ("camera_result", "too_soon") in [(k, m["message"]) for k, m in posted]
    finally:
        gate.set()
        w.stop()
    assert len(finished) == 8                     # every job, taken or refused, freed its kind


# --- stale frames -------------------------------------------------------------------

def test_a_frame_older_than_the_max_age_is_no_frame():
    from robot_fleet_agent.front_frames import FrontFrames
    frames = FrontFrames()
    assert frames.latest(100.0) is None
    frames.put("img", 100.0)
    assert frames.latest(100.0 + cp.FRONT_MAX_AGE_S) == ("img", 100.0)
    assert frames.latest(100.1 + cp.FRONT_MAX_AGE_S) is None
    assert cp.FRONT_MAX_AGE_S < cp.FRONT_OUTAGE_S


def test_the_live_view_goes_black_on_a_stale_frame():
    np = pytest.importorskip("numpy")
    from robot_fleet_agent import video
    from robot_fleet_agent.front_frames import FrontFrames
    from types import SimpleNamespace
    frames, now = FrontFrames(), [100.0]
    m = video.VideoManager(ROBOT, transport=None, frame=lambda: frames.rgb(now[0]))
    image = SimpleNamespace(encoding="bgr8", width=64, height=36, step=64 * 3,
                            data=bytes([200]) * (64 * 36 * 3))
    frames.put(image, 100.0)
    assert m.next_frame().max() == 200
    now[0] = 103.0                                 # the camera stopped 3 s ago
    assert m.next_frame().max() == 0


def test_a_stale_front_frame_is_no_photo_and_taken_at_is_the_frame_time():
    from robot_fleet_agent.front_frames import FrontFrames
    frames, now = FrontFrames(), [1_700_000_000.0]

    def front(quality):                            # what the node's _front_jpeg does
        got = frames.latest(now[0])
        if got is None:
            raise CaptureError(cp.CAMERA_UNAVAILABLE)
        return fake_jpeg(), got[1]

    frames.put("img", 1_699_999_999.0)
    w, posted, _ = worker(FakeTransport(), front=front)
    assert w.run_job(job())["taken_at"] == "2023-11-14T22:13:19.000Z"
    now[0] += 5.0
    posted.clear()
    assert w.run_job(job(request_id="q2")) is None
    assert [(k, m["message"]) for k, m in posted] == [("camera_result", "camera_unavailable")]


# --- when the node subscribes to the raw images -------------------------------------

def test_without_a_lease_the_images_are_only_probed_now_and_then():
    from robot_fleet_agent import front_frames as ff
    frames = ff.FrontFrames()
    assert frames.wanted(0.0)                       # a probe at once
    frames.put("img", 0.4)
    assert not frames.wanted(0.5)                   # a frame came: unsubscribed
    assert not frames.wanted(0.5 + ff.PROBE_EVERY_S - 0.1)
    assert frames.wanted(0.5 + ff.PROBE_EVERY_S)    # the next probe
    # No camera: the probe gives up after its window, and tries again later.
    t = 0.5 + ff.PROBE_EVERY_S
    assert frames.wanted(t + ff.PROBE_WINDOW_S - 0.1)
    assert not frames.wanted(t + ff.PROBE_WINDOW_S)
    assert frames.wanted(t + ff.PROBE_WINDOW_S + ff.PROBE_EVERY_S)
    # One probe missed still keeps state.camera's front.
    assert ff.PROBE_EVERY_S + ff.PROBE_WINDOW_S < cp.FRONT_OUTAGE_S


def test_a_live_session_or_a_photo_keeps_the_images_coming():
    from robot_fleet_agent import front_frames as ff
    frames = ff.FrontFrames(probe_every_s=1000.0)    # leases only, here
    frames.put("img", 0.0)
    frames.wanted(0.0)
    assert not frames.wanted(1.0)
    frames.want("live", 1.0)                        # every frame the session takes
    assert frames.wanted(1.0 + ff.LEASE_S - 0.1)
    assert not frames.wanted(1.0 + ff.LEASE_S + 0.1)
    frames.want("photo", 10.0, for_s=10.0)
    frames.want("photo", 11.0, for_s=1.0)           # a shorter lease does not cut it
    assert frames.wanted(19.9)
    assert not frames.wanted(20.1)


def test_a_photo_waits_briefly_for_a_fresh_frame():
    from robot_fleet_agent.front_frames import FrontFrames
    frames = FrontFrames()
    frames.put("old", 0.0)
    timer = threading.Timer(0.2, lambda: frames.put("new", 100.0))
    timer.start()
    try:
        assert frames.wait_fresh(clock=lambda: 100.5, timeout_s=3.0) == ("new", 100.0)
        assert frames.wanted(100.5)                 # the photo lease, while it waited
    finally:
        timer.cancel()
    assert FrontFrames().wait_fresh(clock=lambda: 100.0, timeout_s=0.3) is None


# --- a real camera's 360° still ---------------------------------------------------

def big_equirect(width=8000):
    """A synthetic 2:1 still that is far over 4 MB as JPEG (noise does not compress)."""
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    rng = np.random.default_rng(7)
    img = rng.integers(0, 256, size=(width // 2, width, 3), dtype=np.uint8)
    img[: width // 4, :, 0] = 235                  # a sky-ish band, still noisy elsewhere
    ok, encoded = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    assert ok
    return encoded.tobytes()


def test_a_real_size_360_photo_is_scaled_and_re_encoded_under_4_mb():
    from robot_fleet_agent.camera_worker import PANO_MAX_SIZE
    from robot_fleet_agent.protocol import SNAPSHOT_MAX_BYTES
    data = big_equirect()
    assert len(data) > 4 * 1024 * 1024 and jpeg_size(data) == (8000, 4000)
    t = FakeTransport()
    w, posted, _ = worker(t, pano=lambda: data)
    message = w.run_job(job(kind="pano360"))
    uploaded = t.uploads[0][1]
    assert len(uploaded) <= SNAPSHOT_MAX_BYTES["pano360"]
    assert (message["width"], message["height"]) == PANO_MAX_SIZE == jpeg_size(uploaded)
    assert message["bytes"] == len(uploaded)
    assert message["sha256"] == hashlib.sha256(uploaded).hexdigest()


def test_a_360_photo_that_cannot_be_made_small_enough_is_camera_unavailable(monkeypatch):
    import builtins
    data = big_equirect(width=6000)
    real_import = builtins.__import__

    def no_opencv(name, *args, **kw):
        if name == "cv2":
            raise ImportError("no OpenCV here")
        return real_import(name, *args, **kw)

    monkeypatch.setattr(builtins, "__import__", no_opencv)
    t = FakeTransport()
    w, posted, _ = worker(t, pano=lambda: data)
    assert w.run_job(job(kind="pano360")) is None
    assert t.uploads == []
    assert [(k, m["message"]) for k, m in posted] == [("camera_result", "camera_unavailable")]
