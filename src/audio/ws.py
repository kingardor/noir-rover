"""`/ws/audio`: the microphone in, his voice out (contract: docs/API.md).

In:  binary frames of 16 kHz mono 16-bit PCM, and JSON `{"type": "ptt", "down": bool}`.
Out: JSON `{"type": "audio", "id", "seq", "sample_rate"}` followed by one binary WAV chunk per
     sentence, and `{"type": "audio_end", "id"}` when the line is done.

The first microphone transmitting PCM holds capture until disconnect or a deliberate
push-to-talk from another browser. Opening a silent tab leaves the microphone alone. The server only has to mount it:

    app.add_api_websocket_route("/ws/audio", lambda ws: audio_socket(ws, core))
"""

from __future__ import annotations

import asyncio
import json
import logging
from urllib.parse import urlparse

log = logging.getLogger("audio.ws")

#: More queued output than this means the browser stopped reading: drop, don't grow.
MAX_QUEUED = 256


def _same_origin(websocket) -> bool:
    origin = websocket.headers.get("origin")
    if not origin:
        return True  # not a browser (a test client, a script on this computer)
    return urlparse(origin).netloc == websocket.headers.get("host")


async def audio_socket(websocket, core) -> None:
    if not _same_origin(websocket):
        await websocket.close(code=4403)
        return
    await websocket.accept()
    loop = asyncio.get_running_loop()
    out: asyncio.Queue = asyncio.Queue()
    closed = False

    def sink(payload) -> bool:
        """Called from the voice thread: hand the message to the event loop, never block."""
        if closed:
            return False
        if out.qsize() > MAX_QUEUED:
            return False
        loop.call_soon_threadsafe(out.put_nowait, payload)
        return True

    detach = core.attach_audio(sink)

    async def sender() -> None:
        while True:
            payload = await out.get()
            if isinstance(payload, (bytes, bytearray)):
                await websocket.send_bytes(bytes(payload))
            else:
                await websocket.send_text(json.dumps(payload))

    task = asyncio.create_task(sender())
    try:
        while True:
            msg = await websocket.receive()
            if msg.get("type") == "websocket.disconnect":
                break
            if msg.get("bytes"):
                core.hear(msg["bytes"], sink=sink)
            elif msg.get("text"):
                try:
                    data = json.loads(msg["text"])
                except json.JSONDecodeError:
                    continue
                if isinstance(data, dict) and data.get("type") == "ptt" and isinstance(data.get("down"), bool):
                    core.push_to_talk(data["down"], sink=sink)
    except Exception as e:  # noqa: BLE001 — the socket went away mid-read
        log.debug("audio socket closed: %s", e)
    finally:
        closed = True
        detach()
        task.cancel()
