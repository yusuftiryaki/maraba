"""The live view end to end on the simulator's camera: the fleet agent's video
manager (robot_fleet_agent.video) streams frames that sim_camera renders for a
moving robot, and an in-process aiortc viewer (the browser's side: recvonly
offer, the robot's answer) receives them — the image pipeline is wired, not the
image judged (sim_camera's own rule: a fake sensor proves the wiring).

ROS-free, but it needs the fleet agent package and aiortc: skipped in the bare
`unit` stage, run in `stack` (the dev container image installs aiortc).
"""

import asyncio
import math
import time

import pytest

aiortc = pytest.importorskip("aiortc")
np = pytest.importorskip("numpy")
video = pytest.importorskip("robot_fleet_agent.video")
protocol = pytest.importorskip("robot_fleet_agent.protocol")

from robot_sim.sim_camera import render  # noqa: E402

SESSION = "66666666-6666-4666-8666-666666666666"
W, H = 640, 480
HFOV = math.radians(62.2)                    # the Pi Camera V2


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


MOUNT_R = rpy(0, 0.35, 0) @ rpy(-math.pi / 2, 0, -math.pi / 2)
MOUNT_T = (0.3, 0.0, 0.35)


class SimCamera:
    """The robot drives ahead at 0.5 m/s past a rock: each frame a new pose."""

    def __init__(self):
        self.start = time.monotonic()
        self.rendered = 0

    def __call__(self):
        x = 0.5 * (time.monotonic() - self.start)
        self.rendered += 1
        return render(W, H, HFOV, MOUNT_T, MOUNT_R, (x, 0.0, 0.0), [(4.0, 0.3, 0.25, 0.4)])


class Transport:
    def __init__(self):
        self.published = []
        self.on_publish = None

    def video_ice(self, session_id):
        return {"session_id": session_id, "expires_at": "2999-01-01T00:00:00Z", "ice_servers": []}

    def publish_signal(self, m):
        self.published.append(m)
        if self.on_publish:
            self.on_publish(m)


async def watch(manager, transport, n):
    from aiortc import RTCPeerConnection, RTCSessionDescription

    pc = RTCPeerConnection()
    pc.addTransceiver("video", direction="recvonly")
    got, tracks = asyncio.Event(), []

    @pc.on("track")
    def on_track(track):
        tracks.append(track)
        got.set()

    await pc.setLocalDescription(await pc.createOffer())
    loop = asyncio.get_running_loop()
    answer = loop.create_future()
    transport.on_publish = lambda m: m["type"] == "answer" and loop.call_soon_threadsafe(
        lambda: answer.done() or answer.set_result(m))
    manager.on_signal(protocol.VideoSignal(SESSION, "offer", sdp=pc.localDescription.sdp))
    m = await asyncio.wait_for(answer, 20)
    await pc.setRemoteDescription(RTCSessionDescription(sdp=m["sdp"], type="answer"))
    await asyncio.wait_for(got.wait(), 20)
    frames, started = [], time.monotonic()
    for _ in range(n):
        frames.append((await asyncio.wait_for(tracks[0].recv(), 20)).to_ndarray(format="rgb24"))
    elapsed = time.monotonic() - started
    await pc.close()
    return frames, elapsed


def test_a_viewer_receives_the_sim_cameras_frames():
    camera = SimCamera()
    transport = Transport()
    manager = video.VideoManager("11111111-1111-4111-8111-111111111111", transport, frame=camera)
    manager.start()
    try:
        frames, elapsed = asyncio.run(watch(manager, transport, 30))
    finally:
        manager.stop()
    assert all(f.shape == (video.HEIGHT, video.WIDTH, 3) for f in frames)
    # 640x480 letterboxed into 640x360: the picture is the sim's (sky above,
    # grass below), not a black frame.
    last = frames[-1].astype(int)
    sky, ground = last[30, 320], last[330, 320]
    assert sky[2] > 150 and sky[2] > sky[0]
    assert ground[1] > ground[0] and ground[1] > ground[2]
    # At most 15 fps: 30 frames take at least ~2 s.
    assert elapsed >= 29 / video.MAX_FPS * 0.9
    assert camera.rendered >= 30
