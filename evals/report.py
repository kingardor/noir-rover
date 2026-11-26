"""Turns a run's rows into the things people read: the per-category table, the list of
failures, the scorecard the Lab shows, and a transcript of every conversation.

A row is one scenario played once: {"id", "category", "trial", "pass", "why", "turns": [...]},
plus "judge" once the judge has read it. Everything here is pure (no model, no clock except
where a time is passed in), so it is tested offline in tests/evals.

Fact checks and the judge are kept apart on purpose: "passed" counts only what could be
checked against the odometry, the tools and the guards; the judge's scores sit beside it.
"""

from __future__ import annotations

import json
import statistics
import tempfile
import time
from pathlib import Path

from evals.judge import SCORES, is_fine

OUT = Path(__file__).parent / "results"
#: Which eval categories make up each number on the Lab's scorecard.
SCORECARD = {"driving": ("driving", "missions"), "conversation": ("conversation",),
             "memory": ("memory", "vision"), "speech": ("speech",)}
ORDER = ("driving", "missions", "conversation", "memory", "vision", "speech")


# ── Numbers ──────────────────────────────────────────────────────────────────────────────

def percentile(values: list[float], q: float) -> float | None:
    """Nearest-rank percentile (q from 0 to 100). None for no values."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, -(-len(ordered) * q // 100))       # ceil(n * q / 100), at least the first
    return ordered[int(min(rank, len(ordered))) - 1]


def spread(values: list[float]) -> dict:
    return {"p50": percentile(values, 50), "p90": percentile(values, 90), "n": len(values)}


def summarise(rows: list[dict], speech: dict | None = None, when: float | None = None) -> dict:
    """Per category: pass counts, how often the first draft of his line stood, latency, and
    the judge's scores where it has read the rows."""
    when = time.time() if when is None else when
    out: dict[str, dict] = {}
    for cat in ORDER:
        rs = [r for r in rows if r["category"] == cat]
        if not rs:
            continue
        ids = list(dict.fromkeys(r["id"] for r in rs))
        turns = [t for r in rs for t in r.get("turns", [])]
        lines = [t for t in turns if not t.get("fast_path") and not t.get("interrupted")]
        summary = {
            "scenarios": len(ids), "trials": len(rs), "passed": sum(bool(r["pass"]) for r in rs),
            "solid": sum(all(r["pass"] for r in rs if r["id"] == i) for i in ids),
            "turns": len(turns), "lines": len(lines),
            "first_draft": sum(not t.get("rewrote") and not t.get("fallback") for t in lines),
            "rewritten": sum(bool(t.get("rewrote")) and not t.get("fallback") for t in lines),
            "fell_back": sum(bool(t.get("fallback")) for t in lines),
            "first_sound_ms": spread([t["first_sound_ms"] for t in turns if t.get("first_sound_ms") is not None]),
            "total_ms": spread([t["total_ms"] for t in turns if t.get("total_ms") and not t.get("interrupted")]),
            "when": when,
        }
        judged = [r["judge"] for r in rs if is_fine(r.get("judge")) is not None]
        if judged:
            summary["judge"] = {"judged": len(judged), "fine": sum(bool(is_fine(j)) for j in judged),
                                **{k: round(statistics.mean(j[k] for j in judged), 2) for k in SCORES}}
        out[cat] = summary
    if speech and speech.get("summary") and "error" not in speech["summary"]:
        s = speech["summary"]
        out["speech"] = {"scenarios": s["of"], "trials": s["of"], "passed": s["passed"], "when": when,
                         **{k: v for k, v in s.items() if k not in ("passed", "of")}}
    elif speech and speech.get("summary"):
        out["speech"] = {"error": speech["summary"]["error"], "when": when}
    return out


def scorecard(categories: dict) -> dict:
    """The four numbers the Lab shows. A number is there only when every category behind it
    has been run; its `when` is the oldest of them."""
    out: dict = {}
    for key, cats in SCORECARD.items():
        parts = [categories.get(c) for c in cats]
        if any(p is None or "passed" not in p for p in parts):
            out[key] = None
            continue
        out[key] = {"score": sum(p["passed"] for p in parts), "of": sum(p["trials"] for p in parts),
                    "when": min(p["when"] for p in parts)}
    return out


def merge(previous: dict | None, new: dict) -> dict:
    """The newest result for each category: a run of only some categories replaces those and
    keeps the others from the last full write, so `--only speech` cannot blank the scorecard."""
    ran = set(new["categories"])
    old_cats = (previous or {}).get("categories") or {}
    cats = {c: old_cats[c] for c in ORDER if c in old_cats and c not in ran}
    cats.update(new["categories"])
    rows = [r for r in (previous or {}).get("rows") or [] if r.get("category") not in ran] + new["rows"]
    speech = new.get("speech") if "speech" in ran else (previous or {}).get("speech")
    out = {"when": new["when"], "args": new.get("args", {}),
           "scorecard": scorecard(cats), "categories": {c: cats[c] for c in ORDER if c in cats},
           "rows": rows}
    if "inputs" in new:
        out["inputs"] = new["inputs"]
    if speech:
        out["speech"] = speech
    return out


# ── The table and the failures ───────────────────────────────────────────────────────────

def _ms(v) -> str:
    return "     –" if v is None else f"{v / 1000:5.2f}s"


def table(categories: dict) -> str:
    """One line per category. Fact checks first, then how his line was arrived at, then
    latency, then the judge (a separate verdict, never mixed into the pass count)."""
    lines = [f"{'category':13} {'passed':>9} {'scenarios':>10}  {'first draft / rewritten / fell back':>35}  "
             f"{'first sound p50  p90':>21}  {'turn p50   p90':>15}  {'judge fine':>10}  char rel spok"]
    total = of = 0
    for cat in ORDER:
        c = categories.get(cat)
        if not c:
            continue
        if "error" in c:
            lines.append(f"{cat:13} could not run: {c['error']}")
            continue
        total, of = total + c["passed"], of + c["trials"]
        if cat == "speech":
            lines.append(f"{cat:13} {c['passed']:>4}/{c['trials']:<4} {'':>10}  "
                         f"{'woke ' + str(c['woke']) + '/' + str(c['said_to_him']) + ', false wakes ' + str(c['false_wakes']) + '/' + str(c['not_said_to_him']):>35}  "
                         f"{'ear ' + _ms(c.get('ear_ms_p50')) + ' ' + _ms(c.get('ear_ms_p90')):>21}")
            continue
        fs, tt = c["first_sound_ms"], c["total_ms"]
        line = (f"{cat:13} {c['passed']:>4}/{c['trials']:<4} {str(c['solid']) + '/' + str(c['scenarios']):>10}  "
                f"{str(c['first_draft']) + ' / ' + str(c['rewritten']) + ' / ' + str(c['fell_back']):>35}  "
                f"{_ms(fs['p50']):>14} {_ms(fs['p90'])}  {_ms(tt['p50']):>8} {_ms(tt['p90'])}")
        j = c.get("judge")
        if j:
            line += f"  {str(j['fine']) + '/' + str(j['judged']):>10}  {j['character']:.1f}  {j['relevance']:.1f}  {j['spoken']:.1f}"
        lines.append(line)
    pct = f"{100 * total / of:.1f}%" if of else "–"
    lines.append(f"{'all':13} {total:>4}/{of:<4} ({pct} of fact checks)")
    return "\n".join(lines)


def conversation(row: dict, width: int = 0) -> str:
    """One played scenario on a line or two: what was said, what was done, what he said."""
    bits = []
    for t in row.get("turns", []):
        facts = "; ".join(t.get("did", []) + t.get("results", []))
        if t.get("fallback"):
            facts = (facts + "; " if facts else "") + "fell back"
        bits.append(f"{t['text']!r} → {t['say']!r}" + (f" [{facts}]" if facts else ""))
    text = "  ·  ".join(bits)
    return text[:width] if width else text


def failures(rows: list[dict]) -> str:
    """Every failed fact check, with what was said and what was done."""
    out = []
    for r in rows:
        if r["pass"]:
            continue
        out.append(f"  {r['id']} (trial {r['trial'] + 1}): {r['why']}")
        for t in r.get("turns", []):
            facts = "; ".join(t.get("did", []) + t.get("results", [])) or "nothing ran"
            out.append(f"      you: {t['text']}\n      noir: {t['say'] or '(silent)'}   [{facts}]")
    return "\n".join(out)


def lowest_judged(rows: list[dict], most: int = 10) -> str:
    judged = [r for r in rows if is_fine(r.get("judge")) is not None]
    judged.sort(key=lambda r: sum(r["judge"][k] for k in SCORES))
    out = []
    for r in judged[:most]:
        j = r["judge"]
        out.append(f"  {r['id']} (trial {r['trial'] + 1}): {j['character']}/{j['relevance']}/{j['spoken']}  {j['problem']}"
                   f"\n      {conversation(r, 260)}")
    return "\n".join(out)


# ── The transcript ───────────────────────────────────────────────────────────────────────

def transcript_md(result: dict) -> str:
    """Every scenario's turns, written out so a person can read what he actually said."""
    when = time.strftime("%d %B %Y, %H:%M", time.localtime(result.get("when") or time.time()))
    out = ["# Noir's evals: what he said", "", f"Written {when}.", "",
           "Each scenario is played several times. Under every line of his is what really happened in "
           "that turn. A line marked *rewritten* failed a guard once; *fell back* means both drafts "
           "failed and a plain sentence was said instead.", "", "```", table(result["categories"]), "```", ""]
    rows = result.get("rows", [])
    for cat in ORDER:
        rs = [r for r in rows if r["category"] == cat]
        if not rs:
            continue
        out += [f"## {cat.capitalize()}", ""]
        for sid in dict.fromkeys(r["id"] for r in rs):
            mine = [r for r in rs if r["id"] == sid]
            out += [f"### {sid} — passed {sum(bool(r['pass']) for r in mine)} of {len(mine)}", ""]
            if mine[0].get("note"):
                out += [f"*{mine[0]['note']}*", ""]
            for r in mine:
                out.append(f"**Trial {r['trial'] + 1}** — " + ("pass" if r["pass"] else f"FAIL: {r['why']}"))
                acts = dict()
                for before, label in r.get("acts", []):
                    acts.setdefault(before, []).append(label)
                for i, t in enumerate(r.get("turns", [])):
                    for label in acts.get(i, []):
                        out.append(f"- *({label})*")
                    out.append(f"- **You:** {t['text']}")
                    out.append(f"  **Noir:** {t['say'] or '(silent)'}")
                    out.append(f"  <sub>{_turn_facts(t)}</sub>")
                j = r.get("judge")
                if is_fine(j) is not None:
                    out.append(f"- Judge: character {j['character']}, relevance {j['relevance']}, "
                               f"spoken {j['spoken']}. {j['problem']}")
                out.append("")
    speech = result.get("speech") or {}
    if speech.get("rows"):
        out += ["## Speech", "", "| | condition | said | heard | woke |", "|---|---|---|---|---|"]
        for r in speech["rows"]:
            mark = "pass" if r["pass"] else f"FAIL: {r['why']}"
            out.append(f"| {mark} | {r['label']} | {r['text']} | {r['heard'] or '(nothing)'} | "
                       f"{'yes' if r['woke'] else 'no'} |")
        out.append("")
    return "\n".join(out)


def _turn_facts(t: dict) -> str:
    bits = []
    plan = t.get("plan") or {}
    planned = [a for part in ("wheels", "skills", "tools") for a in plan.get(part, [])]
    if planned:
        bits.append("planned: " + ", ".join(planned))
    for m in t.get("moves", []):
        if m.get("reason"):
            bits.append(f"arbiter refused {m['do']}: {m['reason']} after {m['done']:g} of {m['asked']:g}")
    if t.get("did"):
        bits.append("wheels: " + ", then ".join(t["did"]))
    if t.get("results"):
        bits.append("results: " + "; ".join(t["results"]))
    if t.get("scene"):
        bits.append("camera: " + t["scene"])
    if t.get("missions"):
        bits.append("running: " + ", ".join(t["missions"]))
    for a in t.get("asked", []):
        bits.append(f"asked \"{a['text']}\" and was told {a['answer']}")
    moved = t.get("moved") or {}
    if any(abs(moved.get(k, 0)) > 0.02 for k in ("forward_m", "left_m")) or abs(moved.get("turned_deg", 0)) > 2:
        bits.append(f"odometry: {moved['forward_m']:+.2f} m forward, {moved['left_m']:+.2f} m left, "
                    f"{moved['turned_deg']:+.0f}°")
    if t.get("fallback"):
        bits.append("fell back (" + "; ".join(t.get("guard", [])) + "); drafts: " + " / ".join(t.get("drafts", [])))
    elif t.get("rewrote"):
        bits.append("rewritten (" + "; ".join(t.get("guard", [])) + "); first draft: "
                    + (t.get("drafts") or [""])[0])
    if t.get("fast_path"):
        bits.append("no model call")
    if t.get("first_sound_ms") is not None:
        bits.append(f"first sound {t['first_sound_ms']} ms, turn {t.get('total_ms')} ms")
    return " · ".join(bits) or "nothing ran"


# ── Files ────────────────────────────────────────────────────────────────────────────────

def read_latest(out: Path = OUT) -> dict | None:
    try:
        data = json.loads((out / "latest.json").read_text())
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _write_text(path: Path, body: str) -> None:
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            f.write(body)
            f.flush()
            tmp.replace(path)
        finally:
            tmp.unlink(missing_ok=True)


def write(result: dict, out: Path = OUT, quick: bool = False) -> list[Path]:
    """Save a run. A quick run is a smoke test, not a score: it goes to quick.json and leaves
    the scorecard alone. Anything else writes a dated copy of this run, then latest.json (the
    newest result for every category) and latest.md."""
    out.mkdir(parents=True, exist_ok=True)
    if quick:
        paths = [out / "quick.json", out / "quick.md"]
        _write_text(paths[0], json.dumps({**result, "scorecard": scorecard(result["categories"])}, indent=1,
                                       default=str))
        _write_text(paths[1], transcript_md(result))
        return paths
    dated = out / f"run-{time.strftime('%Y%m%d-%H%M%S', time.localtime(result['when']))}.json"
    _write_text(dated, json.dumps({**result, "scorecard": scorecard(result["categories"])}, indent=1, default=str))
    merged = merge(read_latest(out), result)
    _write_text(out / "latest.json", json.dumps(merged, indent=1, default=str))
    _write_text(out / "latest.md", transcript_md(merged))
    return [dated, out / "latest.json", out / "latest.md"]
