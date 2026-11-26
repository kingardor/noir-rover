"""The eval report, offline: percentiles, the per-category summary, the scorecard the Lab
reads, merging a partial run, and the transcript."""

from __future__ import annotations

import json

from evals import judge, report, run, scenarios, speech


def t(text="Hi.", say="Hello.", **kw) -> dict:
    return {"text": text, "say": say, "first_sound_ms": 800, "total_ms": 900, "did": [], "results": [],
            "moves": [], "plan": {}, **kw}


def row(id_="chat.hi", category="conversation", trial=0, passed=True, turns=None, **kw) -> dict:
    return {"id": id_, "category": category, "trial": trial, "pass": passed, "why": None if passed else "said nothing",
            "turns": turns if turns is not None else [t()], **kw}


def test_percentile_is_nearest_rank():
    assert report.percentile([], 50) is None
    assert report.percentile([5], 90) == 5
    assert report.percentile([1, 2, 3, 4], 50) == 2
    assert report.percentile(list(range(1, 11)), 90) == 9
    assert report.percentile(list(range(1, 11)), 100) == 10
    assert report.percentile([3, 1, 2], 50) == 2


def test_summarise_counts_passes_drafts_and_latency():
    rows = [row(trial=0), row(trial=1, passed=False, turns=[t(rewrote=True, first_sound_ms=1200, total_ms=1500)]),
            row("chat.who", trial=0, turns=[t(fallback=True, rewrote=True), t(fast_path=True, first_sound_ms=100)])]
    c = report.summarise(rows, when=1000.0)["conversation"]
    assert (c["scenarios"], c["trials"], c["passed"], c["solid"]) == (2, 3, 2, 1)
    assert (c["lines"], c["first_draft"], c["rewritten"], c["fell_back"]) == (3, 1, 1, 1)
    assert c["first_sound_ms"] == {"p50": 800, "p90": 1200, "n": 4}
    assert c["when"] == 1000.0 and "judge" not in c


def test_summarise_keeps_the_judge_apart_from_the_fact_checks():
    good = {"character": 5, "relevance": 4, "spoken": 5, "problem": "none"}
    poor = {"character": 4, "relevance": 2, "spoken": 4, "problem": "ignored the question"}
    rows = [row(judge=good), row(trial=1, judge=poor), row(trial=2, judge={"error": "timeout"})]
    c = report.summarise(rows, when=1.0)["conversation"]
    assert c["passed"] == 3                       # the judge never changes a fact check
    assert c["judge"] == {"judged": 2, "fine": 1, "character": 4.5, "relevance": 3.0, "spoken": 4.5}


def test_scorecard_adds_up_the_categories_behind_each_number():
    cats = report.summarise([row("drive.x", "driving"), row("mission.x", "missions", passed=False),
                             row("memory.x", "memory")], when=5.0)
    card = report.scorecard(cats)
    assert card["driving"] == {"score": 1, "of": 2, "when": 5.0}
    assert card["memory"] is None                  # vision was not run
    assert card["conversation"] is None and card["speech"] is None


def test_scorecard_is_in_the_shape_the_lab_reads(tmp_path, monkeypatch):
    rows = [row("drive.x", "driving"), row("mission.x", "missions"), row(), row("memory.x", "memory"),
            row("vision.x", "vision")]
    sp = {"rows": [], "summary": {"passed": 3, "of": 4, "woke": 2, "said_to_him": 2, "false_wakes": 0,
                                  "not_said_to_him": 1, "ear_ms_p50": 100, "ear_ms_p90": 200}}
    result = {"when": 7.0, "categories": report.summarise(rows, sp, 7.0), "rows": rows, "speech": sp}
    report.write(result, tmp_path)
    data = json.loads((tmp_path / "latest.json").read_text())
    for key in ("driving", "conversation", "memory", "speech"):
        assert set(data["scorecard"][key]) == {"score", "of", "when"}
    assert data["scorecard"]["speech"] == {"score": 3, "of": 4, "when": 7.0}
    assert (tmp_path / "latest.md").read_text().startswith("# Noir's evals")
    assert len(list(tmp_path.glob("run-*.json"))) == 1


def test_a_partial_run_keeps_the_other_categories(tmp_path):
    full = [row("drive.x", "driving"), row("mission.x", "missions"), row()]
    report.write({"when": 1.0, "categories": report.summarise(full, when=1.0), "rows": full}, tmp_path)
    again = [row(passed=False), row(trial=1)]
    report.write({"when": 2.0, "categories": report.summarise(again, when=2.0), "rows": again}, tmp_path)
    data = json.loads((tmp_path / "latest.json").read_text())
    assert data["scorecard"]["driving"] == {"score": 2, "of": 2, "when": 1.0}
    assert data["scorecard"]["conversation"] == {"score": 1, "of": 2, "when": 2.0}
    assert sorted(r["category"] for r in data["rows"]) == ["conversation", "conversation", "driving", "missions"]


def test_a_quick_run_never_touches_the_scorecard(tmp_path):
    rows = [row()]
    paths = report.write({"when": 1.0, "categories": report.summarise(rows, when=1.0), "rows": rows}, tmp_path,
                         quick=True)
    assert [p.name for p in paths] == ["quick.json", "quick.md"]
    assert not (tmp_path / "latest.json").exists()


def test_failures_quote_what_was_said_and_done():
    rows = [row(), row("drive.blocked", "driving", passed=False,
                       turns=[t("Go forward a metre.", "Done.", results=["drove forward 0.3 of 1 m and stopped"])])]
    text = report.failures(rows)
    assert "drive.blocked (trial 1): said nothing" in text
    assert "you: Go forward a metre." in text and "noir: Done." in text and "0.3 of 1 m" in text
    assert "chat.hi" not in text


def test_transcript_shows_every_turn_with_what_happened():
    rows = [row("drive.blocked", "driving", passed=False, note="a box ahead", acts=[[1, "the box is taken away"]],
                turns=[t("Go forward.", "Something is in the way.", plan={"wheels": ["forward 0.5"]},
                         moves=[{"do": "forward", "asked": 0.5, "done": 0.0, "reason": "blocked"}],
                         results=["didn't drive forward 0.5 m: something is in the way"]),
                       t("Try again.", "Half a metre.", did=["drove forward 0.5 m"],
                         moved={"forward_m": 0.5, "left_m": 0.0, "turned_deg": 0.0})],
                judge={"character": 4, "relevance": 5, "spoken": 4, "problem": "none"})]
    md = report.transcript_md({"when": 0.0, "categories": report.summarise(rows, when=0.0), "rows": rows})
    assert "### drive.blocked — passed 0 of 1" in md and "*a box ahead*" in md
    assert "**You:** Go forward." in md and "**Noir:** Something is in the way." in md
    assert "arbiter refused forward: blocked" in md and "*(the box is taken away)*" in md
    assert "odometry: +0.50 m forward" in md and "Judge: character 4" in md


def test_the_judge_is_shown_the_facts_of_each_turn():
    assert judge.facts_line(t(did=["drove forward 0.5 m"])) == "[wheels: drove forward 0.5 m]"
    assert "nothing ran" in judge.facts_line(t())
    text = judge.transcript([t("Have you seen my keys?", "No.", results=["haven't seen keys"])])
    assert text.splitlines() == ["User: Have you seen my keys?", "[results: haven't seen keys]", "Noir: No."]
    assert judge.is_fine({"character": 3, "relevance": 3, "spoken": 5}) is True
    assert judge.is_fine({"character": 5, "relevance": 2, "spoken": 5}) is False
    assert judge.is_fine({"error": "x"}) is None and judge.is_fine(None) is None


def test_scenarios_are_well_formed():
    ids = [s.id for s in scenarios.SCENARIOS]
    assert len(ids) == len(set(ids))
    assert len(ids) >= 100
    assert {s.category for s in scenarios.SCENARIOS} == set(scenarios.CATEGORIES) - {"speech"}
    for s in scenarios.SCENARIOS:
        assert s.says and callable(s.check)
        assert s.agency in ("never", "ask", "limits") and s.answer in ("yes", "no", "silence")
        assert s.camera in (None, "off") or (scenarios.FIXTURES / s.camera).exists()
    # Conversations, not only single requests.
    assert sum(len(s.says) > 1 for s in scenarios.SCENARIOS) >= 30


def test_pick_filters_by_category_quick_and_id():
    assert {s.category for s in run.pick("memory,vision")} == {"memory", "vision"}
    quick = run.pick(quick=True)
    assert 8 <= len(quick) <= 25 and all(s.quick for s in quick)
    assert [s.id for s in run.pick(match=r"^chat\.who$")] == ["chat.who"]


def test_when_patterns_follow_the_recall_wording():
    import time

    assert scenarios.when_patterns(time.time() - 5)[0].startswith("just now")
    assert "yesterday" in scenarios.when_patterns(time.time() - 86400 - 60)
    assert len(scenarios.when_patterns(time.time() - 10 * 86400)) == 2


# ── Speech helpers ───────────────────────────────────────────────────────────────────────

def test_wer_counts_word_edits_and_knows_numbers_and_spellings():
    assert speech.wer("turn left ninety degrees", "Turn left 90 degrees.") == 0
    assert speech.wer("drive forward half a metre", "drive forward half a meter") == 0
    assert speech.wer("follow me", "follow them") == 0.5
    assert speech.wer("", "") == 0 and speech.wer("", "hello") == 1
    assert speech.wer("what do you see", "") == 1


def test_judge_item_says_why_a_clip_fails():
    assert speech.judge_item(True, 1, True, 0.0) is None
    assert "did not wake" in speech.judge_item(True, 1, False, None)
    assert "utterances" in speech.judge_item(True, 2, True, 0.0)
    assert "garbled" in speech.judge_item(True, 1, True, 0.5)
    assert speech.judge_item(False, 1, False, None) is None
    assert "not said to him" in speech.judge_item(False, 1, True, None)
    assert speech.judge_item(None, 0, False, None) is None
    assert "no speech" in speech.judge_item(None, 1, False, None)


def test_conditions_keep_the_voice_and_change_what_is_around_it():
    import numpy as np

    rng = np.random.default_rng(1)
    voice = (0.2 * np.sin(np.arange(8000) / 5)).astype(np.float32)
    clean = speech.condition(voice, "clean", rng)
    assert len(clean) == 8000 + int(2.3 * speech.RATE) and not clean[:100].any()
    quiet = speech.condition(voice, "quiet", rng)
    assert np.abs(quiet).max() == np.float32(np.abs(clean).max() * 0.1)
    noisy = speech.condition(voice, "noisy", rng)
    assert noisy[:100].any()
    assert len(speech.condition(voice, "noise_first", rng)) == len(clean) + int(1.5 * speech.RATE)


def test_speech_summary_counts_wakes_and_false_wakes():
    rows = [{"kind": "spoken", "label": "clean · male am", "addressed": True, "woke": True, "segments": 1,
             "command_wer": 0.0, "ear_ms": 100, "pass": True},
            {"kind": "spoken", "label": "noisy · male am", "addressed": True, "woke": False, "segments": 1,
             "command_wer": None, "ear_ms": 300, "pass": False},
            {"kind": "spoken", "label": "clean · male am", "addressed": False, "woke": False, "segments": 1,
             "command_wer": None, "ear_ms": 200, "pass": True},
            {"kind": "no_speech", "label": "no speech", "addressed": None, "woke": False, "segments": 0,
             "command_wer": None, "ear_ms": 0, "pass": True}]
    s = speech.summarise(rows)
    assert (s["passed"], s["of"], s["woke"], s["said_to_him"], s["false_wakes"]) == (3, 4, 1, 2, 0)
    assert s["heard_nothing"] == 1 and s["ear_ms_p50"] == 200
    assert s["by_condition"]["clean"] == {"passed": 2, "of": 2}
