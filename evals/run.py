"""Behaviour eval: every scenario, several times, through the real lfm3-omni and the simulator.

    uv run python -m evals                          # everything, 3 trials each, then the judge
    uv run python -m evals --only memory --trials 5
    uv run python -m evals --quick --no-judge       # a small smoke subset, once
    uv run python -m evals --resume CHECKPOINT       # path printed at startup

Prints a table per category (fact checks, how often his first draft stood, latency, and the
judge's separate verdict), then every failure with what was said and what was done. Unfiltered complete runs write
evals/results/latest.json (which the Lab's scorecard reads), a dated copy of this run, and
evals/results/latest.md: a transcript of every conversation.

Everything runs in this process against apps built in temp folders. It never talks to a running
server and never touches data/ or settings.json.
"""

from __future__ import annotations

import argparse
import logging
import re
import sqlite3
import sys
import time
from pathlib import Path

from evals import checkpoint, report
from evals.harness import run_scenario
from evals.scenarios import CATEGORIES, SCENARIOS


def pick(only: str = "", quick: bool = False, match: str = "") -> list:
    """The scenarios a run plays: `only` is one or more categories, `match` a pattern on the id."""
    cats = {c.strip() for c in only.split(",") if c.strip()}
    chosen = [s for s in SCENARIOS if not cats or s.category in cats]
    if quick:
        chosen = [s for s in chosen if s.quick]
    if match:
        chosen = [s for s in chosen if re.search(match, s.id)]
    return chosen


def row_of(s, trial: int, run, why: str | None) -> dict:
    return {"id": s.id, "category": s.category, "trial": trial, "pass": why is None, "why": why,
            "note": s.note, "acts": run.acts, "turns": [t.to_dict() for t in run.turns]}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Noir's behaviour evals, against the real model and the simulator.")
    p.add_argument("--trials", type=int, default=3, help="how many times each scenario is played (default 3)")
    p.add_argument("--only", default="", help=f"one or more of: {', '.join(CATEGORIES)}")
    p.add_argument("--quick", action="store_true", help="a small smoke subset, once; does not change the scorecard")
    p.add_argument("--no-judge", action="store_true", help="skip the judge model")
    p.add_argument("--match", default="", help="only scenarios whose id matches this pattern")
    p.add_argument("--voices", type=int, choices=range(1, 5), default=4, help="how many voices the speech eval uses (1 to 4)")
    p.add_argument("--resume", type=Path, metavar="CHECKPOINT", help="continue an interrupted run with its original settings")
    argv = sys.argv[1:] if argv is None else argv
    a = p.parse_args(argv)
    if a.resume and not (len(argv) == 2 and argv[0] == "--resume" or
                         len(argv) == 1 and argv[0].startswith("--resume=")):
        p.error("--resume restores all options from the checkpoint; pass only its path")

    logging.basicConfig(level=logging.ERROR)

    try:
        with checkpoint.open_checkpoint(report.OUT, a.resume) as (path, saved):
            return evaluate(a, path, saved)
    except (OSError, sqlite3.Error) as e:
        print(f"Cannot open or update the evaluation checkpoint: {e}", file=sys.stderr)
        return 1


def evaluate(a, path, saved):
    from evals.judge import JUDGE_MODEL
    from src.brain import Brain

    meta = saved.get("run", "meta")
    if a.resume:
        if not meta:
            print("The checkpoint contains no run settings.")
            return 1
        for key, value in meta["args"].items():
            setattr(a, key, value)
    cats = {c.strip() for c in a.only.split(",") if c.strip()}
    unknown = cats - set(CATEGORIES)
    if unknown:
        print(f"Unknown categories: {', '.join(sorted(unknown))}. Choose from {', '.join(CATEGORIES)}.")
        return 2
    trials = 1 if a.quick else max(1, a.trials)
    chosen = pick(a.only, a.quick, a.match)
    do_speech = (not cats or "speech" in cats) and not a.match
    if not chosen and not do_speech:
        print("No scenarios matched.")
        return 2

    brain = Brain()
    if not brain.available():
        print(f"The model isn't answering ({brain.last_error}).")
        return 1
    fingerprint = checkpoint.inputs(brain, None if a.no_judge else JUDGE_MODEL)
    if meta and meta["inputs"] != fingerprint:
        print("The source, fixtures, host or models changed since this run. Start a fresh evaluation.")
        return 1
    missing = [name for name, digest in fingerprint["models"].items() if not digest]
    if missing:
        print("Missing local evaluation models: " + ", ".join(missing))
        return 1
    if not meta:
        meta = {"started": time.time(), "inputs": fingerprint,
                "args": {k: v for k, v in vars(a).items() if k != "resume"}}
        saved.put("run", "meta", meta)
    print(f"Resume after an interruption with: python -m evals --resume {path}", flush=True)
    if not brain.warm():
        print(f"The model could not warm up ({brain.last_error}).")
        return 1

    started = meta["started"]
    rows: list[dict] = []
    print(f"{len(chosen)} scenarios × {trials} trial{'s' if trials != 1 else ''}"
          + (" + speech" if do_speech else "") + "\n", flush=True)
    for s in chosen:
        for trial in range(trials):
            key = f"{s.id}/{trial}"
            previous = saved.get("trial", key)
            if previous is not None:
                rows.append(previous)
                continue
            run, why = run_scenario(s, brain)
            rows.append(row_of(s, trial, run, why))
            saved.put("trial", key, rows[-1])
            print(f"{'·' if why is None else '✗'} {s.id:28} {report.conversation(rows[-1], 170)}"
                  + (f"\n    ✗ {why}" if why else ""), flush=True)

    speech = None
    if do_speech:
        from evals.speech import run_speech

        print("\nSpeech", flush=True)
        speech = run_speech(voices=a.voices, quick=a.quick, say=lambda line: print(line, flush=True),
                            saved=saved, model_digest=fingerprint["models"][brain.model])
        if "error" in speech["summary"]:
            print(f"The speech eval could not run: {speech['summary']['error']}")
            return 1

    if not a.no_judge and rows:
        from evals.judge import judge_rows, is_fine

        print(f"\nJudging {len(rows)} conversations with {JUDGE_MODEL}", flush=True)
        def save_grade(row):
            saved.put("trial", f"{row['id']}/{row['trial']}", row)
        judge_rows(rows, say=lambda line: print(line, flush=True), on_grade=save_grade)
        if any(r.get("turns") and is_fine(r.get("judge")) is None for r in rows):
            print("Some conversations could not be graded. Resume the checkpoint to retry them.")
            return 1

    result = {"when": started, "inputs": fingerprint,
              "args": {**meta["args"], "trials": trials, "judge": not a.no_judge, "seconds": round(time.time() - started)},
              "categories": report.summarise(rows, speech, started), "rows": rows}
    if speech:
        result["speech"] = speech

    print("\n" + report.table(result["categories"]))
    print("\nFact checks come first; the judge only grades how the lines sound, and is shown beside them.")
    print("Latency is per turn. The simulator runs faster than real time, so a turn's time leaves out most of "
          "the driving;\nfirst sound includes really synthesising the voice, and nobody waits for it to play.")
    fails = report.failures(rows)
    if fails:
        print("\nFailures:\n" + fails)
    if speech and any(not r["pass"] for r in speech["rows"]):
        print("\nSpeech failures:")
        for r in speech["rows"]:
            if not r["pass"]:
                print(f"  {r['label']}: {r['text']!r} → {r['heard']!r}: {r['why']}")
    if not a.no_judge:
        low = report.lowest_judged(rows)
        if low:
            print("\nLowest judged:\n" + low)

    partial = a.quick or bool(cats or a.match) or (do_speech and a.voices < 4)
    paths = report.write(result, out=report.OUT, quick=partial)
    path.unlink(missing_ok=True)
    print(f"\n{round(time.time() - started)} s" + ("  (a partial run: the scorecard is unchanged)" if partial else ""))
    for path in paths:
        print(f"→ {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
