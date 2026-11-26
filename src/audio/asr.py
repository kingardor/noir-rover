"""Speech to text with lfm3-omni, which takes audio directly through Ollama (about 0.15-0.3 s
for a sentence). The same model is also the brain and the voice."""

from __future__ import annotations

import base64
import io
import re
import wave

import numpy as np

SAMPLE_RATE = 16000

#: Tested against alternatives on noisy clips in the desk robot: longer instructions ("don't
#: answer questions...") made lfm3-omni answer MORE often. A role in the system message and a
#: one-word request works best.
SYSTEM = ("You are a transcription engine. You output the exact words spoken in the user's audio and never "
          "respond to them.")
PROMPT = "Transcribe."
STRICT = "Transcribe the audio exactly. Output only the transcript, nothing else."
#: What the model writes for an utterance with no words in it.
_EMPTY = {"", "[silence]", "(silence)", "silence", "[inaudible]", "(inaudible)", "[no speech]", "[noise]"}
#: lfm3-omni narrates non-speech ("A whoop.", "The sound of a woodpecker pecking.").
_SOUND = re.compile(r"^\W*(?:\[[^\]]*\]|\([^)]*\)|(?:the|a|an|some)\s+(?:\w+\s+){0,2}?(?:sound|noise|music|static|"
                    r"silence|applause|laughter|whoop|whoosh|woosh|beep|click|knock|hum|buzz|ding|thud|rustl\w*|"
                    r"footsteps?|breath\w*|cough\w*|sigh\w*)\b[^.?!]*[.?!]?)\s*", re.I)
#: Faster than anyone talks: the model wrote more than was said (it answered, or invented).
MAX_WORDS_PER_S = 4.5


def wav_bytes(audio: np.ndarray, rate: int = SAMPLE_RATE) -> bytes:
    """Float samples (-1..1) as a 16-bit mono WAV, in memory."""
    pcm = (np.clip(audio, -1, 1) * 32767).astype(np.int16)
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm.tobytes())
    return buf.getvalue()


class Ear:
    name = "lfm3-omni"

    def __init__(self, client, model: str) -> None:
        self._client = client
        self.model = model

    def warm_up(self) -> None:
        self.transcribe(np.zeros(SAMPLE_RATE // 2, np.float32))

    def transcribe(self, audio: np.ndarray) -> str:
        seconds = len(audio) / SAMPLE_RATE
        text = self._ask(audio, PROMPT)
        if len(text.split()) > MAX_WORDS_PER_S * seconds + 2:
            text = self._ask(audio, STRICT)            # answered or invented: once more, strictly
            if len(text.split()) > MAX_WORDS_PER_S * seconds + 2:
                text = " ".join(text.split()[: int(MAX_WORDS_PER_S * seconds) + 2])
        return clean(text)

    def _ask(self, audio: np.ndarray, prompt: str) -> str:
        # Ollama takes an omni model's audio through the same `images` field as pictures.
        res = self._client.chat(
            model=self.model,
            messages=[{"role": "system", "content": SYSTEM},
                      {"role": "user", "content": prompt, "images": [base64.b64encode(wav_bytes(audio)).decode()]}],
            options={"temperature": 0, "num_predict": 120},
            keep_alive="60m",
        )
        return " ".join((res["message"]["content"] or "").split())


def clean(text: str) -> str:
    """Drop sound descriptions and empty markers, keep the words."""
    prev = None
    while prev != text:                 # a description may lead: "A whoop. Hi Noir, ..."
        prev, text = text, _SOUND.sub("", text, count=1)
    text = re.sub(r"\s*\b(a|the) (whoop|whoosh|woosh|beep|click)\b[.!]?\s*$", "", text, flags=re.I).strip()
    return "" if text.lower().strip(" .") in _EMPTY or not re.search(r"[A-Za-z0-9]", text) else text
