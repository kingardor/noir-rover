"""The lfm3-omni ear: noise narration filtered out, answers-instead-of-transcripts caught."""

from __future__ import annotations

import numpy as np
import pytest

from src.audio.asr import Ear, clean


@pytest.mark.parametrize("raw,expected", [
    ("A whoop. Hi Noir, how are you today?", "Hi Noir, how are you today?"),
    ("I need to finish this report by Friday. A whoop.", "I need to finish this report by Friday."),
    ("The sound of a woodpecker pecking.", ""),
    ("The sound of a woodpecker pecking. Hey Noir, what time is it?", "Hey Noir, what time is it?"),
    ("[music] Noir, follow me", "Noir, follow me"),
    ("[silence]", ""),
    ("...", ""),
    # real speech that merely contains sound words must survive
    ("Tap twice on the floor.", "Tap twice on the floor."),
    ("Music is great.", "Music is great."),
    ("Noir, hum a song.", "Noir, hum a song."),
])
def test_clean(raw, expected):
    assert clean(raw) == expected


class FakeClient:
    def __init__(self, *answers):
        self.answers = list(answers)
        self.calls = []

    def chat(self, **kw):
        self.calls.append(kw)
        return {"message": {"content": self.answers.pop(0)}}


def test_transcribe_uses_a_system_role_and_sends_wav():
    client = FakeClient("Noir, turn left.")
    assert Ear(client, "lfm3-omni").transcribe(np.zeros(16000, np.float32)) == "Noir, turn left."
    msgs = client.calls[0]["messages"]
    assert msgs[0]["role"] == "system" and "never respond" in msgs[0]["content"]
    import base64
    assert base64.b64decode(msgs[1]["images"][0])[:4] == b"RIFF"
    assert client.calls[0]["options"]["temperature"] == 0


def test_an_answer_instead_of_a_transcript_is_retried():
    """One second of audio can't hold 30 words: the model answered. Ask again, strictly."""
    long = "Fifteen percent of eighty is twelve, which you can work out by " + "taking ten percent and halving it " * 3
    client = FakeClient(long, "What's 15% of 80?")
    assert Ear(client, "lfm3-omni").transcribe(np.zeros(16000, np.float32)) == "What's 15% of 80?"
    assert len(client.calls) == 2


def test_still_too_long_is_cut_to_what_fits():
    client = FakeClient("word " * 40, "word " * 40)
    assert len(Ear(client, "lfm3-omni").transcribe(np.zeros(16000, np.float32)).split()) <= 7
