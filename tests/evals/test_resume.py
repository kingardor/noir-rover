"""Interrupting the real runner between trials and between grades keeps completed work."""

from types import SimpleNamespace

import pytest

from evals import checkpoint, judge, report, run
from src import brain

GOOD = {"character": 4, "spoken": 4, "relevance": 4, "problem": "none"}


def test_filtered_run_resumes_observations_and_grades(tmp_path, monkeypatch):
    monkeypatch.setattr(report, "OUT", tmp_path)
    monkeypatch.setattr(brain, "Brain", lambda: SimpleNamespace(available=lambda: True, warm=lambda: True))
    fingerprint = {"models": {"brain": "digest"}, "source": "before"}
    monkeypatch.setattr(checkpoint, "inputs", lambda *args: fingerprint.copy())
    monkeypatch.setattr(run, "pick", lambda *args: [SimpleNamespace(id="chat", category="conversation", note="")])
    attempts = []
    def scenario(*args):
        attempts.append(True)
        if len(attempts) == 2:
            raise KeyboardInterrupt
        turn = {"say": "Hello.", "text": "Hi.", "did": [], "results": []}
        return SimpleNamespace(acts=[], turns=[SimpleNamespace(to_dict=lambda: turn)]), None
    monkeypatch.setattr(run, "run_scenario", scenario)
    grades = []
    def grade(*args):
        grades.append(True)
        if len(grades) == 2:
            raise KeyboardInterrupt
        return GOOD
    monkeypatch.setattr(judge, "judge", grade)
    import ollama
    monkeypatch.setattr(ollama, "Client", lambda **kw: SimpleNamespace(generate=lambda **kw: None))
    (tmp_path / "latest.json").write_text("prior full scorecard")

    with pytest.raises(KeyboardInterrupt):
        run.main(["--only", "conversation", "--trials", "2"])
    path, = tmp_path.glob("pending*.sqlite")
    fingerprint["source"] = "changed"
    assert run.main(["--resume", str(path)]) == 1
    assert len(attempts) == 2
    fingerprint["source"] = "before"
    with pytest.raises(KeyboardInterrupt):
        run.main(["--resume", str(path)])
    assert run.main(["--resume", str(path)]) == 0
    assert len(attempts) == 3
    assert len(grades) == 3
    assert not path.exists()
    assert (tmp_path / "latest.json").read_text() == "prior full scorecard"
    assert (tmp_path / "quick.md").is_file()


def test_speech_resume_skips_completed_items(tmp_path, monkeypatch):
    import numpy as np
    from evals import speech
    from src.audio import listener

    # A quick run has only synthetic clean samples, two saved clips and the silence controls.
    monkeypatch.setattr(listener, "Listener", lambda *a: SimpleNamespace(hands_free=True))
    monkeypatch.setattr(speech, "tts", lambda *a: np.ones(1600, np.float32))
    heard = []
    def transcribe(audio, ear):
        heard.append(True)
        if len(heard) == 3:
            raise KeyboardInterrupt
        return [], 0, 0
    monkeypatch.setattr(speech, "_hear", transcribe)
    with checkpoint.open_checkpoint(tmp_path, None) as (path, saved):
        with pytest.raises(KeyboardInterrupt):
            speech.run_speech(quick=True, saved=saved, say=lambda line: None)
    with checkpoint.open_checkpoint(tmp_path, path) as (_, saved):
        result = speech.run_speech(quick=True, saved=saved, say=lambda line: None)
    assert len(heard) == len(result["rows"]) + 1
    assert result["summary"]["of"] == 13
