"""The robot's live view: one WebRTC session at a time, in a thread of its own. ROS-free.

orchadOS docs/arayuzler.md "Robot görev protokolü" › "Kamera" (video_signal);
spec 2026-12-04-filo-haritasi-design.md §5.4.

    browser ──offer (video_signal, server broadcast)──▶ VideoManager.on_signal
      robot-video `ice` (ICE servers, the session's end) ──▶ RTCPeerConnection
      sendonly VP8 track of the front camera: 640×360, at most 15 fps
      ──answer (video_signal on the robot's channel)──▶ browser
    ends on: the browser's bye, the session's end (expires_at, re-read from
    `ice` every RECHECK_S: an extension or a close the bye did not bring),
    no connection within CONNECT_TIMEOUT_S, a newer offer (replaced).
    Offers are set up one at a time (a quick second one waits, then replaces
    the first); a bye during the set-up ends it, and the ICE candidates the
    browser trickles before the offer is applied are kept until it is.

⚠️ Optional: aiortc (with PyAV) is not a ROS dependency. Without it
`available()` is False, state.camera says live=false and offers are answered
with a bye. ⚠️ Never in the mission's way: the session lives in its own
asyncio loop on its own thread; on_signal only hands the message over, and
frames are taken from the latest image the node stored (no ROS call here).
Encoding is aiortc's VP8 (libvpx), starting at 500 kbit/s and capped at
MAX_BITRATE (600 kbit/s; spec target ~500 kbit/s over 4G): aiortc raises the
encoder's target to whatever the browser's REMB estimate says (up to its own
1.5 Mbit/s), so the VP8 encoder aiortc makes is ours (install_bitrate_cap):
a Vp8Encoder whose target_bitrate never goes over the cap. When the CPU is
short, frames are simply produced later (the fps drops). Nothing is recorded.
"""

from __future__ import annotations

import asyncio
import fractions
import logging
import threading
import time
from datetime import datetime, timezone
from typing import Any, Callable, Dict, List, Optional

from robot_fleet_agent.protocol import VideoSignal, video_signal

_LOG = logging.getLogger(__name__)

WIDTH, HEIGHT = 640, 360
MAX_FPS = 15
CONNECT_TIMEOUT_S = 30.0
RECHECK_S = 30.0
VIDEO_CLOCK = 90000
_KEEP_BYES = 50
# The live view's VP8 bitrate ceiling, bit/s (whatever REMB says).
MAX_BITRATE = 600_000


def available() -> bool:
    """aiortc and PyAV importable (the robot reports live only then)."""
    try:
        import aiortc  # noqa: F401
        import av  # noqa: F401
        import numpy  # noqa: F401
    except Exception:  # noqa: BLE001 — ImportError, or a broken native library
        return False
    return True


_CAPPED: Dict[str, Any] = {}


def capped_vp8_encoder() -> Any:
    """A new aiortc VP8 encoder whose target bitrate stays <= MAX_BITRATE."""
    cls = _CAPPED.get("vp8")
    if cls is None:
        from aiortc.codecs.vpx import Vp8Encoder

        class CappedVp8Encoder(Vp8Encoder):
            # aiortc's RTCRtpSender sets target_bitrate from every REMB; the
            # encoder reopens libvpx with it (minrate = maxrate = target).
            @property
            def target_bitrate(self) -> int:
                return Vp8Encoder.target_bitrate.fget(self)

            @target_bitrate.setter
            def target_bitrate(self, bitrate: int) -> None:
                Vp8Encoder.target_bitrate.fset(self, min(int(bitrate), MAX_BITRATE))

        cls = _CAPPED["vp8"] = CappedVp8Encoder
    encoder = cls()
    encoder.target_bitrate = encoder.target_bitrate        # the start value, capped too
    return encoder


def install_bitrate_cap() -> None:
    """Make aiortc's senders use capped_vp8_encoder() for VP8 (idempotent).

    ⚠️ aiortc has no public bitrate setting: its RTCRtpSender calls the
    module-level get_encoder(codec) it imported (aiortc 1.9 – 1.17, setup.py
    pins that range). This process only streams the live view, so replacing
    it for the whole process is what we want."""
    import aiortc.rtcrtpsender as sender

    if getattr(sender.get_encoder, "capped", False):
        return
    original = sender.get_encoder

    def get_encoder(codec):
        if codec.mimeType.lower() == "video/vp8":
            return capped_vp8_encoder()
        return original(codec)

    get_encoder.capped = True
    sender.get_encoder = get_encoder


def _parse_ts(value: Any) -> Optional[float]:
    if not isinstance(value, str):
        return None
    try:
        return datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def _iso(now: float) -> str:
    stamp = datetime.fromtimestamp(now, tz=timezone.utc).isoformat(timespec="milliseconds")
    return stamp.replace("+00:00", "Z")


def fit_frame(rgb: Any) -> Any:
    """An RGB uint8 HxWx3 array scaled (nearest, no OpenCV needed) and
    letterboxed into WIDTH x HEIGHT."""
    import numpy as np

    h, w = rgb.shape[:2]
    scale = min(WIDTH / w, HEIGHT / h)
    nw, nh = max(1, int(round(w * scale))), max(1, int(round(h * scale)))
    ys = np.minimum((np.arange(nh) / scale).astype(np.int64), h - 1)
    xs = np.minimum((np.arange(nw) / scale).astype(np.int64), w - 1)
    out = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    top, left = (HEIGHT - nh) // 2, (WIDTH - nw) // 2
    out[top:top + nh, left:left + nw] = rgb[ys][:, xs, :3]
    return out


class VideoManager:
    """frame(): the latest front camera image as RGB HxWx3 uint8, or None.
    transport: video_ice(session_id) and publish_signal(message)."""

    def __init__(self, robot_id: str, transport: Any, frame: Callable[[], Any],
                 clock: Callable[[], float] = time.time,
                 connect_timeout_s: float = CONNECT_TIMEOUT_S, recheck_s: float = RECHECK_S):
        self._robot_id = robot_id
        self._transport = transport
        self._frame = frame
        self._clock = clock
        self._connect_timeout_s = connect_timeout_s
        self._recheck_s = recheck_s
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._session: Optional[Dict[str, Any]] = None   # on the loop only
        self._offer_lock: Optional[asyncio.Lock] = None   # made on the loop
        self._byes: List[str] = []                        # sessions the browser ended
        self.frames_sent = 0
        self.ended: List[str] = []                       # reasons, for tests and logs

    # --- any thread -----------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        ready = threading.Event()

        def run():
            self._loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self._loop)
            self._offer_lock = asyncio.Lock()
            ready.set()
            self._loop.run_forever()

        self._thread = threading.Thread(target=run, name="fleet-video", daemon=True)
        self._thread.start()
        ready.wait(5.0)

    def stop(self, timeout: float = 5.0) -> None:
        loop = self._loop
        if loop is None:
            return
        try:
            asyncio.run_coroutine_threadsafe(
                self._end("closed", send_bye=True), loop).result(timeout)
        except Exception:  # noqa: BLE001 — shutting down anyway
            pass
        loop.call_soon_threadsafe(loop.stop)
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = self._loop = None

    def on_signal(self, signal: VideoSignal) -> None:
        """From the Realtime thread: never waits."""
        loop = self._loop
        if loop is None:
            return
        asyncio.run_coroutine_threadsafe(self._handle(signal), loop)

    @property
    def session_id(self) -> Optional[str]:
        s = self._session
        return s["id"] if s else None

    # --- the loop -------------------------------------------------------------

    async def _handle(self, signal: VideoSignal) -> None:
        try:
            if signal.type == "offer":
                await self._offer(signal.video_session_id, signal.sdp or "")
            elif signal.type == "ice":
                s = self._session
                if s and s["id"] == signal.video_session_id and signal.candidate:
                    if s["early"] is not None:          # before the offer is applied
                        s["early"].append(signal.candidate)
                    else:
                        await self._add_candidate(s, signal.candidate)
            elif signal.type == "bye":
                self._remember_bye(signal.video_session_id)
                s = self._session
                if s and s["id"] == signal.video_session_id:
                    await self._end(signal.reason or "closed", send_bye=False)
        except Exception:  # noqa: BLE001 — a bad signal must not take the loop down
            _LOG.exception("video signal %s failed", signal.type)
            if signal.type == "offer":
                await self._end("no_connection", send_bye=True, session_id=signal.video_session_id)

    def _remember_bye(self, session_id: str) -> None:
        self._byes.append(session_id)
        del self._byes[:-_KEEP_BYES]

    async def _offer(self, session_id: str, sdp: str) -> None:
        # One offer at a time: a second one waits here and then replaces the
        # first, which is fully set up (or ended) by then — never two peer
        # connections, and none left behind.
        async with self._offer_lock:
            await self._set_up(session_id, sdp)

    async def _set_up(self, session_id: str, sdp: str) -> None:
        if session_id in self._byes:                    # the browser gave up already
            return
        if self._session is not None:
            await self._end("replaced", send_bye=False)
        if not available():
            self._bye(session_id, "no_connection")
            return
        from aiortc import (RTCConfiguration, RTCIceServer, RTCPeerConnection,
                            RTCRtpSender, RTCSessionDescription)
        install_bitrate_cap()

        # The session exists from here on, so a bye during the set-up finds
        # it (and _end closes whatever pc it has by then).
        session: Dict[str, Any] = {"id": session_id, "pc": None, "expires": None,
                                   "connected": False, "task": None, "early": []}
        self._session = session
        loop = asyncio.get_running_loop()
        try:
            ice = await loop.run_in_executor(None, self._transport.video_ice, session_id)
        except Exception as err:  # noqa: BLE001 — closed, expired, or no network
            _LOG.warning("video %s: no ICE servers (%s); not answering", session_id, err)
            if self._session is session:
                self._session = None
            return
        if self._session is not session:                # a bye (or the end) meanwhile
            return
        servers = [RTCIceServer(urls=s.get("urls"), username=s.get("username"),
                                credential=s.get("credential"))
                   for s in ice.get("ice_servers") or [] if isinstance(s, dict) and s.get("urls")]
        pc = RTCPeerConnection(RTCConfiguration(iceServers=servers))
        session["pc"] = pc
        session["expires"] = _parse_ts(ice.get("expires_at"))

        @pc.on("connectionstatechange")
        async def on_state():
            if pc.connectionState == "connected":
                session["connected"] = True
            elif pc.connectionState in ("failed", "closed") and self._session is session:
                await self._end("no_connection", send_bye=True)

        transceiver = pc.addTransceiver(FrameTrack(self), direction="sendonly")
        vp8 = [c for c in RTCRtpSender.getCapabilities("video").codecs
               if c.mimeType.lower() == "video/vp8"]
        if vp8:
            transceiver.setCodecPreferences(vp8)
        try:
            await pc.setRemoteDescription(RTCSessionDescription(sdp=sdp, type="offer"))
            early, session["early"] = session["early"], None
            for candidate in early:                     # trickled before the offer was applied
                await self._add_candidate(session, candidate)
            # aiortc gathers every candidate in setLocalDescription: the
            # answer is complete (no trickle from the robot).
            await pc.setLocalDescription(await pc.createAnswer())
        except Exception:  # noqa: BLE001
            if self._session is not session:            # ended meanwhile: the closed pc refused
                return
            raise
        if self._session is not session:                # ended meanwhile: _end closed pc
            return
        self._transport.publish_signal(video_signal(
            self._robot_id, _iso(self._clock()), session_id, "answer",
            sdp=pc.localDescription.sdp))
        session["task"] = asyncio.ensure_future(self._watch(session))

    async def _add_candidate(self, session: Dict[str, Any], c: Dict[str, Any]) -> None:
        from aiortc.sdp import candidate_from_sdp

        text = str(c.get("candidate") or "")
        if not text:
            return
        candidate = candidate_from_sdp(text.split(":", 1)[1] if text.startswith("candidate:")
                                       else text)
        candidate.sdpMid = c.get("sdpMid")
        candidate.sdpMLineIndex = c.get("sdpMLineIndex")
        await session["pc"].addIceCandidate(candidate)

    async def _watch(self, session: Dict[str, Any]) -> None:
        started = self._clock()
        next_check = started + self._recheck_s
        loop = asyncio.get_running_loop()
        while self._session is session:
            now = self._clock()
            if not session["connected"] and now - started >= self._connect_timeout_s:
                await self._end("no_connection", send_bye=True)
                return
            if session["expires"] is not None and now >= session["expires"]:
                await self._end("expired", send_bye=True)
                return
            if now >= next_check:
                next_check = now + self._recheck_s
                try:
                    ice = await loop.run_in_executor(None, self._transport.video_ice,
                                                     session["id"])
                    session["expires"] = _parse_ts(ice.get("expires_at")) or session["expires"]
                except Exception as err:  # noqa: BLE001
                    if getattr(err, "status", None) in (404, 409):
                        await self._end("closed", send_bye=False)
                        return
            await asyncio.sleep(0.5)

    async def _end(self, reason: str, send_bye: bool, session_id: Optional[str] = None) -> None:
        s = self._session
        if s is None or (session_id is not None and s["id"] != session_id):
            if send_bye and session_id is not None:
                self._bye(session_id, reason)
            return
        self._session = None
        self.ended.append(reason)
        if send_bye:                                    # first: closing the pc takes a while
            self._bye(s["id"], reason)
        task = s.get("task")
        if task is not None and task is not asyncio.current_task():
            task.cancel()
        if s["pc"] is not None:
            try:
                await s["pc"].close()
            except Exception:  # noqa: BLE001
                pass
        _LOG.info("video %s ended: %s", s["id"], reason)

    def _bye(self, session_id: str, reason: str) -> None:
        self._transport.publish_signal(video_signal(
            self._robot_id, _iso(self._clock()), session_id, "bye", reason=reason))

    # --- frames (the loop) ----------------------------------------------------

    def next_frame(self) -> Any:
        import numpy as np

        try:
            rgb = self._frame()
        except Exception:  # noqa: BLE001 — a bad frame is a black one
            rgb = None
        if rgb is None:
            return np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        return fit_frame(rgb)


def _track_base():
    try:
        from aiortc import MediaStreamTrack
    except Exception:  # noqa: BLE001
        return object
    return MediaStreamTrack


class FrameTrack(_track_base()):  # type: ignore[misc]
    """The front camera as a video track: the latest frame, at most MAX_FPS."""

    kind = "video"

    def __init__(self, manager: VideoManager):
        super().__init__()
        self._manager = manager
        self._start: Optional[float] = None
        self._count = 0

    async def recv(self):
        import av

        now = time.monotonic()
        if self._start is None:
            self._start = now
        due = self._start + self._count / MAX_FPS
        if due > now:
            await asyncio.sleep(due - now)
        # Late (a slow CPU): the clock moves on, so the fps drops, the
        # timestamps stay true.
        elapsed = time.monotonic() - self._start
        self._count = max(self._count + 1, int(elapsed * MAX_FPS) + 1)
        frame = av.VideoFrame.from_ndarray(self._manager.next_frame(), format="rgb24")
        frame.pts = int(elapsed * VIDEO_CLOCK)
        frame.time_base = fractions.Fraction(1, VIDEO_CLOCK)
        self._manager.frames_sent += 1
        return frame
