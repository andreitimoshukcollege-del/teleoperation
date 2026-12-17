"""One live camera feed on ADR 0014's wire (docs/adr/0032 decision 3): the sender side of ``Teleop.CameraHost``.

Copies of ``Streaming/SubscriberTracker.cs``, ``FramePacer.cs`` and ``CameraStreamer.cs``, with the socket. The pacer is
pinned by ``golden/camera-wire-v1.json``; the rules the viewer's reassembler depends on are kept as the C# keeps them:

- every chunk of a frame carries the same stamp, ``sendTicks`` included, read once before the first chunk;
- frame ids never restart below where they were: the first is milliseconds since boot, so a restarted sender starts
  ahead of every id it sent before, and every frame that starts sending consumes one, even one that fails partway.

The newest keepalive's sender is the subscriber, until none has come for the timeout: a second viewer takes the stream
over rather than sharing it. An observer (a version-2 keepalive with role 1, ADR 0014 amendment 7) is tracked apart: it
gets copies of the frames at no more than two a second, paced on its own, and never displaces the primary. The decisions
live in :class:`Streamer` (no socket), pinned by the golden file's ``streamer`` steps. Ticks are CLOCK_MONOTONIC
nanoseconds, the clock RobotHost reads on Linux.
"""

from __future__ import annotations

import socket
import threading
import time
from typing import Callable, Optional, Tuple

from . import camwire

TICKS_PER_SECOND = 1_000_000_000


class FramePacer:
    """Thins frames to the viewer's requested rate, on capture time, with a tenth of a period of slack."""

    def __init__(self, ticks_per_second: int):
        self.tps = ticks_per_second
        self.has_sent = False
        self.last = 0

    def should_send(self, frame_ticks: int, max_fps: int) -> bool:
        if not self.has_sent or max_fps == 0:
            return True
        period = self.tps // max_fps
        return frame_ticks - self.last >= period - period // 10

    def mark_sent(self, frame_ticks: int) -> None:
        self.has_sent = True
        self.last = frame_ticks

    def reset(self) -> None:
        self.has_sent = False


class SubscriberTracker:
    def __init__(self, timeout_ticks: int):
        if timeout_ticks <= 0:
            raise ValueError("the timeout must be positive")
        self.timeout = timeout_ticks
        self.target = None
        self.last_seen = 0
        self.max_fps = 0

    def observe(self, sender, max_fps: int, now: int) -> bool:
        changed = self.target is None or self.target != sender or now - self.last_seen > self.timeout
        self.target, self.last_seen, self.max_fps = sender, now, max_fps
        return changed

    def active(self, now: int) -> Optional[Tuple[object, int]]:
        if self.target is None or now - self.last_seen > self.timeout:
            return None
        return self.target, self.max_fps


class Streamer:
    """``CameraStreamer.cs`` without the socket: ``send(datagram, target) -> bool``. Not thread-safe on its own."""

    def __init__(self, send: Callable[[bytes, object], bool], clock: Callable[[], int], timeout_ticks: int, first_frame_id: int):
        self._send = send
        self._clock = clock
        self._subscribers = SubscriberTracker(timeout_ticks)
        self._pacer = FramePacer(TICKS_PER_SECOND)
        self._observers = SubscriberTracker(timeout_ticks)
        self._observer_pacer = FramePacer(TICKS_PER_SECOND)
        self.next_frame_id = first_frame_id & 0xFFFFFFFF
        self.frames_sent = self.frames_paced = self.frames_failed = self.frames_without_subscriber = 0
        self.bytes_sent = self.subscribes = self.ignored = 0
        self.observer_frames_sent = self.observer_frames_failed = self.observer_bytes_sent = self.observer_subscribes = 0
        self.last_was_observer = False

    def handle(self, data: bytes, sender, now: int) -> bool:
        """A datagram on the port; True when the target of that keepalive's role changed (see ``last_was_observer``)."""
        sub = camwire.decode_subscribe_role(data)
        if sub is None:
            self.ignored += 1
            return False
        fps, _, role = sub
        if role == camwire.ROLE_OBSERVER:
            self.last_was_observer = True
            self.observer_subscribes += 1
            changed = self._observers.observe(sender, camwire.observer_rate(fps), now)
            if changed:
                self._observer_pacer.reset()
            return changed
        self.last_was_observer = False
        self.subscribes += 1
        changed = self._subscribers.observe(sender, fps, now)
        if changed:
            self._pacer.reset()
        return changed

    def wanted(self, now: int) -> bool:
        return self._subscribers.active(now) is not None or self._observers.active(now) is not None

    def offer(self, jpeg: bytes, capture_ticks: int, width: int, height: int, now: int) -> str:
        """The primary's outcome: ``sent``, ``no-subscriber``, ``paced``, ``send-failed`` or ``unsendable``."""
        p = self._subscribers.active(now)
        o = self._observers.active(now)
        pace = now if capture_ticks == camwire.UNSET else capture_ticks
        to_p = p is not None and self._pacer.should_send(pace, p[1])
        to_o = o is not None and self._observer_pacer.should_send(pace, o[1])
        if p is None:
            self.frames_without_subscriber += 1
        elif not to_p:
            self.frames_paced += 1
        if not to_p and not to_o:
            return "paced" if p is not None else "no-subscriber"
        if camwire.chunk_count(len(jpeg)) == 0 or len(jpeg) > camwire.MAX_FRAME_BYTES or width <= 0 or height <= 0:
            if to_p:
                self.frames_failed += 1
            if to_o:
                self.observer_frames_failed += 1
            return "unsendable" if p is not None else "no-subscriber"
        stamp = camwire.FrameStamp(self.next_frame_id, capture_ticks, self._clock(), TICKS_PER_SECOND, width, height)
        self.next_frame_id = (self.next_frame_id + 1) & 0xFFFFFFFF
        p_failed = False
        for chunk in camwire.encode_chunks(stamp, jpeg):
            if to_p:
                if self._send(chunk, p[0]):
                    self.bytes_sent += len(chunk)
                else:
                    to_p, p_failed = False, True
            if to_o:
                if self._send(chunk, o[0]):
                    self.observer_bytes_sent += len(chunk)
                else:
                    to_o = False
                    self.observer_frames_failed += 1
            if not to_p and not to_o:
                break
        if to_o:
            self._observer_pacer.mark_sent(pace)
            self.observer_frames_sent += 1
        if p is None:
            return "no-subscriber"
        if p_failed:
            self.frames_failed += 1
            return "send-failed"
        if not to_p:
            return "paced"
        self._pacer.mark_sent(pace)
        self.frames_sent += 1
        return "sent"


class CameraFeed:
    """A UDP port a viewer subscribes to; :meth:`offer` sends it frames. Thread-safe: the render loop polls keepalives,
    an encoder thread offers frames."""

    def __init__(self, name: str, port: int, subscriber_timeout_s: float = 3.0, clock: Callable[[], int] = time.monotonic_ns,
                 bind: str = "0.0.0.0"):
        self.name = name
        self.port = port
        self._clock = clock
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        self._sock.bind((bind, port))
        self._sock.setblocking(False)
        self._lock = threading.Lock()
        self._streamer = Streamer(self._sendto, clock, int(subscriber_timeout_s * TICKS_PER_SECOND), clock() // 1_000_000)
        self.subscriber_changes = []  # (ticks, address) each time the primary changed
        self.observer_changes = []  # (ticks, address) each time the observer changed

    def _sendto(self, datagram: bytes, target) -> bool:
        try:
            self._sock.sendto(datagram, target)
            return True
        except OSError:
            return False

    def __getattr__(self, name):
        # the counters and next_frame_id live on the streamer (frames_sent, bytes_sent, subscribes, observer_..., ...)
        if name.startswith("_"):
            raise AttributeError(name)
        return getattr(self._streamer, name)

    def poll(self) -> None:
        """Takes every waiting keepalive; anything else is counted and ignored."""
        while True:
            try:
                data, sender = self._sock.recvfrom(64)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return  # an ICMP error from a viewer that went away
            with self._lock:
                now = self._clock()
                if self._streamer.handle(data, sender, now):
                    (self.observer_changes if self._streamer.last_was_observer else self.subscriber_changes).append((now, sender))

    def wanted(self) -> bool:
        """Whether a frame offered now would go anywhere (so the render loop can skip encoding)."""
        with self._lock:
            return self._streamer.wanted(self._clock())

    def offer(self, jpeg: bytes, capture_ticks: int, width: int, height: int) -> str:
        """``sent``, ``no-subscriber``, ``paced``, ``send-failed`` or ``unsendable`` (the primary's)."""
        with self._lock:
            return self._streamer.offer(jpeg, capture_ticks, width, height, self._clock())

    def close(self) -> None:
        self._sock.close()
