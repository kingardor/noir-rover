"""/ws/audio: PCM in, hold-to-talk control, his voice out as WAV chunks, newest socket wins."""

from __future__ import annotations

import asyncio
import json

from src.audio.ws import audio_socket


class FakeCore:
    def __init__(self):
        self.heard, self.ptt, self.sinks = [], [], []

    def attach_audio(self, sink):
        self.sinks.append(sink)
        return lambda: self.sinks.remove(sink)

    def hear(self, pcm, *, sink):
        self.heard.append(pcm)

    def push_to_talk(self, down, *, sink):
        self.ptt.append(down)


class FakeSocket:
    def __init__(self, incoming, origin=None, host="localhost:8012"):
        self.headers = {"host": host, **({"origin": origin} if origin else {})}
        self.incoming = list(incoming)
        self.sent: list = []
        self.accepted = False
        self.closed_with = None

    async def accept(self):
        self.accepted = True

    async def close(self, code=1000):
        self.closed_with = code

    async def receive(self):
        await asyncio.sleep(0.02)
        if self.incoming:
            item = self.incoming.pop(0)
            if callable(item):
                item()
                return {"type": "websocket.receive", "text": "{}"}
            return item
        return {"type": "websocket.disconnect"}

    async def send_text(self, text):
        self.sent.append(json.loads(text))

    async def send_bytes(self, data):
        self.sent.append(data)


def test_audio_in_and_ptt():
    core = FakeCore()
    ws = FakeSocket([{"type": "websocket.receive", "bytes": b"\x00\x01"},
                     {"type": "websocket.receive", "text": json.dumps({"type": "ptt", "down": True})},
                     {"type": "websocket.receive", "text": "not json"},
                     {"type": "websocket.receive", "text": json.dumps({"type": "ptt", "down": False})}],
                    origin="http://localhost:8012")
    asyncio.run(audio_socket(ws, core))
    assert ws.accepted and core.heard == [b"\x00\x01"] and core.ptt == [True, False]
    assert core.sinks == []                                  # detached on close


def test_voice_out_in_order():
    core = FakeCore()

    def speak():
        sink = core.sinks[0]
        sink({"type": "audio", "id": "t1", "seq": 0, "sample_rate": 24000})
        sink(b"RIFF....")
        sink({"type": "audio_end", "id": "t1"})

    ws = FakeSocket([speak, {"type": "websocket.receive", "text": "{}"}])
    asyncio.run(audio_socket(ws, core))
    assert ws.sent == [{"type": "audio", "id": "t1", "seq": 0, "sample_rate": 24000}, b"RIFF....",
                       {"type": "audio_end", "id": "t1"}]


def test_foreign_origin_is_refused():
    core = FakeCore()
    ws = FakeSocket([], origin="http://evil.example")
    asyncio.run(audio_socket(ws, core))
    assert not ws.accepted and ws.closed_with == 4403 and core.sinks == []
