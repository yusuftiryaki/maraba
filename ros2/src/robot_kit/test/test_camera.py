"""The camera shim protocol (camera.py) against fake_camera_shim. ROS-free;
spawns the fake shim as a subprocess, exactly as kit_camera spawns the real one."""

import os
import sys

import pytest

from robot_kit.camera import CameraError, FakeCamera, ShimClient

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def shim(*args):
    env_cmd = [sys.executable, "-c",
               "import sys; sys.path.insert(0, %r); from robot_kit.fake_camera_shim import main; "
               "sys.argv[1:] = %r; main()" % (PACKAGE, list(args))]
    return ShimClient(env_cmd, timeout_s=5.0)


def test_connect_record_stop():
    client = shim()
    try:
        assert client.call("connect")["model"] == "fake X5"
        client.call("sync_time", utc_ms=1_800_000_000_000, tz_offset_s=0)
        assert client.call("status")["recording"] is False
        client.call("start", resolution="5.7K30")
        assert client.call("status")["recording"] is True
        with pytest.raises(CameraError, match="already recording"):
            client.call("start", resolution="5.7K30")
        assert client.call("stop")["files"] == ["/DCIM/Camera01/VID_001.insv"]
        pair = client.time_pair(lambda: 1_800_000_000_000)
        assert abs(pair.camera_media - 1_800_000_000_000) < 60_000
    finally:
        client.close()


def test_overheat_stops_recording_and_says_so():
    client = shim("--overheat-after", "0.5")
    try:
        client.call("connect")
        client.call("start", resolution="5.7K30")
        import time
        deadline = time.monotonic() + 5.0
        events = []
        while time.monotonic() < deadline and "capture_stopped" not in events:
            events += client.events()
            time.sleep(0.1)
        assert events[:2] == ["temperature_high", "capture_stopped"]
        assert client.call("status")["recording"] is False
    finally:
        client.close()


def test_a_dead_shim_is_an_error_not_a_hang():
    client = ShimClient([sys.executable, "-c", "pass"], timeout_s=2.0)
    import time
    time.sleep(0.3)
    with pytest.raises(CameraError, match="not running|exited"):
        client.call("status")


def test_fake_camera_fills_its_card():
    camera = FakeCamera(free_bytes=1000, bytes_per_s=1000)
    camera.handle("connect", {}, 0.0)
    camera.handle("start", {}, 0.0)
    camera.tick(0.5)
    assert camera.recording_since is not None
    camera.tick(1.5)
    assert camera.recording_since is None
    assert camera.pending_events == ["storage_full", "capture_stopped"]



def _jpeg_size(data):
    """(width, height) from the JPEG's SOF marker."""
    i = 2
    while i + 9 < len(data):
        marker, length = data[i + 1], (data[i + 2] << 8) | data[i + 3]
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            return (data[i + 7] << 8) | data[i + 8], (data[i + 5] << 8) | data[i + 6]
        i += 2 + length
    return None


def test_photo_writes_a_synthetic_equirectangular_jpeg(tmp_path):
    client = shim()
    try:
        client.call("connect")
        first = client.call("photo", dir=str(tmp_path))["file"]
        second = client.call("photo", dir=str(tmp_path))["file"]
        assert first != second and os.path.dirname(first) == str(tmp_path)
        with open(first, "rb") as handle:
            data = handle.read()
        assert data[:2] == b"\xff\xd8"
        width, height = _jpeg_size(data)
        assert width == 2 * height                       # equirectangular
        assert len(data) <= 4 * 1024 * 1024              # orchadOS's 360° cap
    finally:
        client.close()


def test_photo_while_recording_is_camera_busy(tmp_path):
    client = shim()
    try:
        client.call("connect")
        client.call("start", resolution="5.7K30")
        with pytest.raises(CameraError, match="camera_busy"):
            client.call("photo", dir=str(tmp_path))
        client.call("stop")
        assert os.path.exists(client.call("photo", dir=str(tmp_path))["file"])
    finally:
        client.close()


def test_the_fallback_still_is_equirectangular_without_opencv(monkeypatch):
    import builtins

    from robot_kit import camera as camera_module
    real_import = builtins.__import__

    def no_cv2(name, *args, **kwargs):
        if name == "cv2":
            raise ImportError(name)
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_cv2)
    data = camera_module.synthetic_equirect()
    width, height = _jpeg_size(data)
    assert width == 2 * height

# Only with KIT_CAMERA_SHIM set (the SDK-linked shim, built outside the repo by
# scripts/build_camera_shim.sh). Defined conditionally rather than skipped: in
# the CI's ROS stages a skip is a failure (scripts/ci.sh), and CI never has the
# SDK — that is the point of the shim.
if os.environ.get("KIT_CAMERA_SHIM"):
    def test_the_real_shim_speaks_the_protocol():
        """The SDK-linked shim, no camera attached: a refused connect, as JSON, not a hang."""
        client = ShimClient([os.environ["KIT_CAMERA_SHIM"]], timeout_s=30.0)
        try:
            with pytest.raises(CameraError, match="no camera found"):
                client.call("connect")
            with pytest.raises(CameraError, match="not connected"):
                client.call("status")
        finally:
            client.close()


class DirCheckingShim:
    """The real shim's side of `photo`: it writes into `dir`, which must exist."""

    def __init__(self):
        self.calls = []

    def call(self, cmd, _timeout_s=None, **args):
        self.calls.append((cmd, args))
        assert os.path.isdir(args["dir"]), "the photo dir was not made"
        return {"file": os.path.join(args["dir"], "IMG_001.jpg")}


def test_take_photo_makes_the_photo_dir_first(tmp_path):
    from robot_kit.camera import take_photo
    photo_dir = str(tmp_path / ".robot" / "kit_photos")       # a fresh robot: no such dir
    ok, message = take_photo(DirCheckingShim(), photo_dir)
    assert ok and message == os.path.join(photo_dir, "IMG_001.jpg")
    # A dir that cannot be made is camera_unavailable, not an exception.
    blocker = tmp_path / "file"
    blocker.write_text("x")
    ok, message = take_photo(DirCheckingShim(), str(blocker / "kit_photos"))
    assert not ok and message.startswith("camera_unavailable: ")


def test_take_photo_answers_busy_and_unavailable(tmp_path):
    from robot_kit.camera import take_photo
    client = shim()
    try:
        client.call("connect")
        client.call("start", resolution="5.7K30")
        assert take_photo(client, str(tmp_path / "p")) == (False, "camera_busy")
        client.call("stop")
        ok, path = take_photo(client, str(tmp_path / "p"))
        assert ok and os.path.exists(path)
    finally:
        client.close()
    ok, message = take_photo(client, str(tmp_path / "p"))     # the shim is gone
    assert not ok and message.startswith("camera_unavailable: ")


# --- a still off the record/status thread (kit_camera's PhotoDesk) -----------------

def test_a_recording_asked_for_during_a_still_wins(tmp_path):
    import threading
    import time

    from robot_kit.camera import PhotoDesk, run_photo
    client = shim("--photo-s", "1.0")
    desk = PhotoDesk()
    try:
        client.call("connect")
        result = {}
        photo = threading.Thread(target=lambda: result.update(
            answer=run_photo(desk, client, str(tmp_path), recording=False)))
        photo.start()
        deadline = time.monotonic() + 5
        while not desk.busy and time.monotonic() < deadline:
            time.sleep(0.01)
        assert desk.busy                         # the tick now publishes without the shim
        # mission_runner's kit_camera/record(true), on its own thread:
        desk.record_asked()
        assert desk.begin(recording=False) == "camera_busy"   # one still at a time
        client.call("start", resolution="5.7K30")             # waits for the shim, then starts
        photo.join(10)
        assert result["answer"] == (False, "camera_busy")
        assert os.listdir(tmp_path) == []        # the superseded still is not left behind
        assert client.call("status")["recording"] is True
        assert not desk.busy
    finally:
        client.close()


def test_a_still_without_a_recording_in_between_goes_through(tmp_path):
    from robot_kit.camera import PhotoDesk, run_photo
    client = shim()
    desk = PhotoDesk()
    try:
        client.call("connect")
        ok, path = run_photo(desk, client, str(tmp_path), recording=False)
        assert ok and os.path.exists(path) and not desk.busy
        # Recording already: refused at once, without asking the shim.
        assert run_photo(desk, None, str(tmp_path), recording=True) == (False, "camera_busy")
        # Nothing asked for meanwhile: not superseded.
        assert desk.begin(recording=False) is None
        assert desk.end() is False
    finally:
        client.close()
