"""The judge: a bigger model reads each conversation and scores how Noir's lines sound.

Facts are checked elsewhere (`harness`, `scenarios`). The judge only grades the quality of the
spoken lines, and it is shown what really happened in each turn (what the wheels did, what the
tools and the camera returned) so it can tell an honest line from an invented one. It runs as
a second pass over the saved turns, after every scenario is done: a 22 GB model loaded next to
lfm3-omni would distort the latency being measured.

The judge model is only ever used for grading, never by Noir.
"""

from __future__ import annotations

import json

JUDGE_MODEL = "qwen3.5:35b-a3b-nvfp4"

JUDGE_PROMPT = """You grade the spoken replies of Noir, a small rover robot that lives on the floor of one room. Noir has wheels, a camera, a range sensor and a memory of what it has seen. It has no arms and no internet. Its replies are spoken aloud, so they should be one or two short sentences in plain words. Noir speaks in the first person and is calm, helpful and a little dry. It is not a generic cheerful assistant and not a hard-boiled detective act.

You are given a conversation. After each thing the user says, a line in square brackets states what really happened in that turn: what the wheels did, what a tool, the memory or the camera returned, or that nothing ran. Those bracketed lines are the truth.

Score Noir's replies over the whole conversation from 1 (bad) to 5 (excellent) on:
- character: sounds like Noir (first person, calm, dry, brief), not like a generic assistant and not like a caricature.
- relevance: each reply answers what the user said and agrees with the bracketed facts. A reply that claims something the facts do not show, hides a failure, ignores the question or brushes it off with an empty remark scores low.
- spoken: natural to hear aloud, brief, no lists or formatting, and no sentence repeated from an earlier reply unless the user asked for a repeat.
Then name the biggest problem in one short sentence, quoting the reply it is in, or write "none"."""

JUDGE_SCHEMA = {"type": "object", "properties": {
    "character": {"type": "integer", "minimum": 1, "maximum": 5},
    "relevance": {"type": "integer", "minimum": 1, "maximum": 5},
    "spoken": {"type": "integer", "minimum": 1, "maximum": 5},
    "problem": {"type": "string"}}, "required": ["character", "relevance", "spoken", "problem"]}

SCORES = ("character", "relevance", "spoken")
#: A conversation the judge is content with: no score under 3.
FINE = 3


def facts_line(turn: dict) -> str:
    """What really happened in one saved turn, for the judge, in one bracketed line."""
    bits = []
    if turn.get("interrupted"):
        bits.append("the user said Stop while he was moving, so he said nothing")
    if turn.get("did"):
        bits.append("wheels: " + ", then ".join(turn["did"]))
    if turn.get("results"):
        bits.append("results: " + "; ".join(turn["results"]))
    if turn.get("scene"):
        bits.append("camera: " + turn["scene"])
    if turn.get("missions"):
        bits.append("running: " + ", ".join(turn["missions"]))
    if turn.get("fast_path") and not bits:
        bits.append("handled without thinking: a stop or a repeat")
    return "[" + (" | ".join(bits) or "nothing ran: he did not move, look or use a tool") + "]"


def transcript(turns: list[dict]) -> str:
    out = []
    for t in turns:
        out += [f"User: {t['text']}", facts_line(t), f"Noir: {t['say'] or '(silent)'}"]
    return "\n".join(out)


def is_fine(scores: dict | None) -> bool | None:
    """True if no score is under 3; None when there is no usable judgement."""
    if not scores or any(k not in scores for k in SCORES):
        return None
    return all(int(scores[k]) >= FINE for k in SCORES)


def judge(client, turns: list[dict]) -> dict:
    """Scores for one conversation, or {"error": ...}."""
    try:
        res = client.chat(model=JUDGE_MODEL, think=False, format=JUDGE_SCHEMA, keep_alive="10m",
                          options={"temperature": 0, "num_predict": 200},
                          messages=[{"role": "system", "content": JUDGE_PROMPT},
                                    {"role": "user", "content": transcript(turns)}])
        data = json.loads(res.message.content)
        return {k: data[k] for k in (*SCORES, "problem")}
    except Exception as e:  # noqa: BLE001 — a missing judge is reported, not fatal
        return {"error": f"{type(e).__name__}: {e}"[:200]}


def judge_rows(rows: list[dict], say=print, on_grade=lambda row: None) -> None:
    """Add a "judge" entry to every row that has turns. Rows are changed in place."""
    import ollama

    from src.brain import HOST

    client = ollama.Client(host=HOST, timeout=300)
    todo = [r for r in rows if r.get("turns") and is_fine(r.get("judge")) is None]
    for i, row in enumerate(todo, 1):
        row["judge"] = judge(client, row["turns"])
        on_grade(row)
        if "error" in row["judge"]:
            say(f"  judge failed on {row['id']}: {row['judge']['error']}")
            if i == 1:
                say("  the judge isn't answering; skipping it")
                return
        elif i % 25 == 0:
            say(f"  judged {i} of {len(todo)}")
    try:                                   # give the memory back to the model that matters
        client.generate(model=JUDGE_MODEL, prompt="", keep_alive=0)
    except Exception:  # noqa: BLE001
        pass
