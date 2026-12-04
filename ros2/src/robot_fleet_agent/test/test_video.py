"""The live view manager against an in-process aiortc viewer (the browser's
side: a recvonly offer, the robot's answer, frames). ROS-free; skipped where
aiortc is not installed (the bare `unit` runner). docs/arayuzler.md "Kamera".
"""

import asyncio
import time
from datetime import datetime, timedelta, timezone

import pytest

from robot_fleet_agent import video
from robot_fleet_agent.protocol import VideoSignal

SESSION = "66666666-6666-4666-8666-666666666666"
ROBOT = "11111111-1111-4111-8111-111111111111"


class FakeTransport:
    """robot-video `ice` and the robot's channel."""

    def __init__(self, expires_in_s=300.0, closed_after=None):
        self.expires_in_s = expires_in_s
        self.closed_after = closed_after
        self.ice_calls = 0
        self.published = []
        self.on_publish = None

    def video_ice(self, session_id):
        self.ice_calls += 1
        if self.closed_after is not None and self.ice_calls > self.closed_after:
            err = Exception("over")
            err.status = 409
            raise err
        until = datetime.now(timezone.utc) + timedelta(seconds=self.expires_in_s)
        return {"session_id": session_id, "expires_at": until.isoformat().replace("+00:00", "Z"),
                "ice_servers": []}

    def publish_signal(self, m):
        self.published.append(m)
        if self.on_publish:
            self.on_publish(m)


def test_without_aiortc_the_robot_says_no(monkeypatch):
    monkeypatch.setattr(video, "available", lambda: False)
    t = FakeTransport()
    m = video.VideoManager(ROBOT, t, frame=lambda: None)
    m.start()
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp="v=0"))
        deadline = time.time() + 5
        while not t.published and time.time() < deadline:
            time.sleep(0.05)
    finally:
        m.stop()
    assert [(p["type"], p.get("reason")) for p in t.published][0] == ("bye", "no_connection")


aiortc = pytest.importorskip("aiortc")
np = pytest.importorskip("numpy")


def gradient():
    h, w = 480, 640
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[: h // 2] = (170, 205, 235)                     # sky
    img[h // 2:] = (46, 125, 50)                        # grass
    return img


async def view(manager, transport, frames=5, answer_timeout=20.0, keep_open=False):
    """The browser's side: returns the received frames (as arrays) and the pc."""
    from aiortc import RTCPeerConnection, RTCSessionDescription

    pc = RTCPeerConnection()
    pc.addTransceiver("video", direction="recvonly")
    tracks = []
    got = asyncio.Event()

    @pc.on("track")
    def on_track(track):
        tracks.append(track)
        got.set()

    await pc.setLocalDescription(await pc.createOffer())
    loop = asyncio.get_running_loop()
    answer = loop.create_future()

    def on_publish(m):
        if m["type"] == "answer":
            loop.call_soon_threadsafe(lambda: answer.done() or answer.set_result(m))

    transport.on_publish = on_publish
    manager.on_signal(VideoSignal(SESSION, "offer", sdp=pc.localDescription.sdp))
    m = await asyncio.wait_for(answer, answer_timeout)
    assert m["video_session_id"] == SESSION
    await pc.setRemoteDescription(RTCSessionDescription(sdp=m["sdp"], type="answer"))
    await asyncio.wait_for(got.wait(), 20)
    out = []
    for _ in range(frames):
        frame = await asyncio.wait_for(tracks[0].recv(), 20)
        out.append(frame.to_ndarray(format="rgb24"))
    if not keep_open:
        await pc.close()
    return out, pc


def run_manager(transport, frame=gradient, **kw):
    m = video.VideoManager(ROBOT, transport, frame=frame, **kw)
    m.start()
    return m


def test_a_viewer_receives_640x360_vp8_frames():
    t = FakeTransport()
    m = run_manager(t)
    try:
        frames, _ = asyncio.run(view(m, t))
        assert all(f.shape == (video.HEIGHT, video.WIDTH, 3) for f in frames)
        top, bottom = frames[-1][40, 320], frames[-1][320, 320]
        assert top[2] > top[1] > top[0]                 # sky: blue over green over red
        assert bottom[1] > bottom[0] and bottom[1] > bottom[2]   # grass: green
        answer = [p for p in t.published if p["type"] == "answer"][0]
        assert "VP8" in answer["sdp"]
    finally:
        m.stop()


def test_the_session_ends_at_its_time_with_a_bye():
    t = FakeTransport(expires_in_s=2.0)
    m = run_manager(t)
    try:
        asyncio.run(view(m, t, frames=2, keep_open=True))
        deadline = time.time() + 10
        while "expired" not in m.ended and time.time() < deadline:
            time.sleep(0.1)
        assert "expired" in m.ended
        assert ("bye", "expired") in [(p["type"], p.get("reason")) for p in t.published]
    finally:
        m.stop()


def test_a_session_the_server_closed_ends_on_the_recheck():
    t = FakeTransport(closed_after=1)
    m = run_manager(t, recheck_s=0.5)
    try:
        asyncio.run(view(m, t, frames=2, keep_open=True))
        deadline = time.time() + 10
        while not m.ended and time.time() < deadline:
            time.sleep(0.1)
        assert m.ended == ["closed"]
        assert m.session_id is None
    finally:
        m.stop()


def test_no_connection_in_time_says_bye_no_connection():
    t = FakeTransport()
    m = run_manager(t, connect_timeout_s=1.0)
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp=_offer_sdp()))
        deadline = time.time() + 15
        while "no_connection" not in m.ended and time.time() < deadline:
            time.sleep(0.1)
        assert m.ended == ["no_connection"]
        assert t.published[-1]["type"] == "bye"
    finally:
        m.stop()


def test_a_newer_offer_replaces_the_session_and_the_browsers_bye_ends_it():
    t = FakeTransport()
    m = run_manager(t)
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp=_offer_sdp()))
        other = "77777777-7777-4777-8777-777777777777"
        _wait(lambda: m.session_id == SESSION)
        m.on_signal(VideoSignal(other, "offer", sdp=_offer_sdp()))
        _wait(lambda: m.session_id == other)
        assert m.ended == ["replaced"]
        m.on_signal(VideoSignal(other, "bye", reason="closed"))
        _wait(lambda: m.session_id is None)
        assert m.ended == ["replaced", "closed"]
    finally:
        m.stop()


def _wait(cond, seconds=15):
    deadline = time.time() + seconds
    while not cond():
        assert time.time() < deadline, "timed out"
        time.sleep(0.05)


def _offer_sdp():
    from aiortc import RTCPeerConnection

    async def make():
        pc = RTCPeerConnection()
        pc.addTransceiver("video", direction="recvonly")
        await pc.setLocalDescription(await pc.createOffer())
        sdp = pc.localDescription.sdp
        await pc.close()
        return sdp

    return asyncio.run(make())


def test_the_vp8_bitrate_stays_capped_whatever_remb_says():
    import av
    import aiortc.rtcrtpsender as sender
    from aiortc.codecs import get_capabilities
    from aiortc.rtcrtpparameters import RTCRtpCodecParameters

    video.install_bitrate_cap()
    video.install_bitrate_cap()                       # idempotent
    vp8 = RTCRtpCodecParameters(mimeType="video/VP8", clockRate=90000, payloadType=96)
    encoder = sender.get_encoder(vp8)                 # what RTCRtpSender calls
    assert encoder.target_bitrate <= video.MAX_BITRATE
    frame = av.VideoFrame.from_ndarray(video.fit_frame(gradient()), format="rgb24")
    frame.pts, frame.time_base = 0, video.fractions.Fraction(1, video.VIDEO_CLOCK)
    encoder.encode(frame)
    # A REMB of 1.5 Mbit/s (aiortc's RTCRtpSender sets target_bitrate from it).
    encoder.target_bitrate = 1_500_000
    assert encoder.target_bitrate == video.MAX_BITRATE
    frame.pts = 3000
    encoder.encode(frame)                             # libvpx reopened at the new target
    assert encoder.codec.bit_rate <= video.MAX_BITRATE
    # A lower estimate still goes through (4G getting worse).
    encoder.target_bitrate = 300_000
    assert encoder.target_bitrate == 300_000
    # Other codecs are aiortc's own.
    opus = RTCRtpCodecParameters(mimeType="audio/opus", clockRate=48000, channels=2,
                                 payloadType=111)
    assert type(sender.get_encoder(opus)).__name__ == "OpusEncoder"
    assert get_capabilities("video")                  # aiortc itself untouched


def test_a_live_session_uses_the_capped_encoder():
    t = FakeTransport()
    m = run_manager(t)
    try:
        asyncio.run(view(m, t, frames=2, keep_open=True))
        robot_sender = m._session["pc"].getSenders()[0]
        encoder = robot_sender._RTCRtpSender__encoder       # aiortc's, made on the first frame
        assert type(encoder).__name__ == "CappedVp8Encoder"
        encoder.target_bitrate = 1_500_000                  # what a REMB does
        assert encoder.target_bitrate == video.MAX_BITRATE
    finally:
        m.stop()


class SlowIce(FakeTransport):
    """robot-video `ice` over a slow 4G link: the offer's set-up takes a while."""

    def __init__(self, delay_s=0.5, **kw):
        super().__init__(**kw)
        self.delay_s = delay_s

    def video_ice(self, session_id):
        time.sleep(self.delay_s)
        return super().video_ice(session_id)


def _record_peer_connections(monkeypatch):
    made = []

    class Recorded(aiortc.RTCPeerConnection):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            made.append(self)

    monkeypatch.setattr(aiortc, "RTCPeerConnection", Recorded)
    return made


def test_two_quick_offers_leave_one_peer_connection(monkeypatch):
    sdp = _offer_sdp()
    made = _record_peer_connections(monkeypatch)
    t = SlowIce()
    m = run_manager(t)
    other = "77777777-7777-4777-8777-777777777777"
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp=sdp))
        m.on_signal(VideoSignal(other, "offer", sdp=sdp))       # before the first is set up
        _wait(lambda: [p["video_session_id"] for p in t.published
                       if p["type"] == "answer"] == [SESSION, other])
        _wait(lambda: m.session_id == other)
        assert m.ended == ["replaced"]
        assert len(made) == 2
        _wait(lambda: made[0].connectionState == "closed")      # the first one: closed
        assert made[1].connectionState != "closed"
    finally:
        m.stop()
    assert all(pc.connectionState == "closed" for pc in made)


def test_a_bye_during_the_set_up_ends_it_without_an_answer(monkeypatch):
    sdp = _offer_sdp()
    made = _record_peer_connections(monkeypatch)
    t = SlowIce(delay_s=0.5)
    m = run_manager(t)
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp=sdp))
        _wait(lambda: m.session_id == SESSION)
        m.on_signal(VideoSignal(SESSION, "bye", reason="closed"))   # while `ice` is asked
        _wait(lambda: m.session_id is None)
        time.sleep(1.0)                                            # the `ice` answer comes
        assert m.session_id is None
        assert [p["type"] for p in t.published] == []              # no answer, no bye back
        assert made == []                                          # no peer connection made
        # A bye for an offer still waiting its turn: that offer is never set up.
        third = "88888888-8888-4888-8888-888888888888"
        m.on_signal(VideoSignal(third, "bye", reason="closed"))
        m.on_signal(VideoSignal(third, "offer", sdp=sdp))
        time.sleep(1.0)
        assert m.session_id is None and made == []
    finally:
        m.stop()


def test_a_bye_while_the_answer_is_made_closes_the_peer_connection(monkeypatch):
    sdp = _offer_sdp()
    made = _record_peer_connections(monkeypatch)
    t = FakeTransport()
    m = run_manager(t)
    real = aiortc.RTCPeerConnection.setRemoteDescription

    async def slow_remote(self, description):
        m.on_signal(VideoSignal(SESSION, "bye", reason="closed"))
        await asyncio.sleep(0.3)                                    # the bye is handled here
        return await real(self, description)

    monkeypatch.setattr(aiortc.RTCPeerConnection, "setRemoteDescription", slow_remote)
    try:
        m.on_signal(VideoSignal(SESSION, "offer", sdp=sdp))
        _wait(lambda: len(made) == 1 and made[0].connectionState == "closed")
        time.sleep(0.5)
        assert m.session_id is None and m.ended == ["closed"]
        assert [p["type"] for p in t.published] == []
    finally:
        m.stop()
