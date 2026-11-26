"""The Casebook: one diary entry per day, in Noir's voice, built only from what he logged.

A small model cannot write a whole cited entry in one go: asked for one, it copies the log
out line by line. So the entry is written the way he does everything else, in small steps:
the day's log is cut into a few groups of lines, the model turns each group into one short
paragraph, and every sentence is then checked against the lines it draws on. A time, number
or name that is not in those lines gets the sentence dropped. If nothing survives, the entry
is the plain timeline. The title is made from the day's numbers, not written by the model.
A day with nothing in it says so in one line and makes no model call.
"""

from __future__ import annotations

import math
import re
import time
from datetime import date as Date
from typing import Any

from src.memory import Store

SYSTEM = (
    "You are Noir, a small home rover, writing tonight's diary. First person, past tense, dry "
    "and brief, plain words. Use only the notes you are given: keep every time, number, name "
    "and place exactly as written, and add nothing that is not in them."
)
ASK = "Write these notes as one short diary paragraph: two or three sentences."
MAX_GROUPS = 3              # paragraphs about the timeline; the day's totals make one more
LINES_PER_GROUP = 6
_SENTENCE_END = re.compile(r"(?<=[.!?])\s+(?=[A-Z0-9\"“'])")
_TIME = re.compile(r"\b\d{1,2}:\d{2}\b")
_WORD = re.compile(r"[a-z][a-z'’-]+")
# Words too common to tie a sentence to one log line.
_COMMON = set("the a an and then at in on of to i it was were my me first saw seen had not there "
              "with for from that this by as view".split())

_NUMBER_WORDS = {"two": "2", "three": "3", "four": "4", "five": "5", "six": "6", "seven": "7",
                 "eight": "8", "nine": "9", "ten": "10", "eleven": "11", "twelve": "12",
                 "fifteen": "15", "twenty": "20", "thirty": "30", "forty": "40", "fifty": "50",
                 "hundred": "100", "dozen": "12", "once": "1", "twice": "2"}
# Words that may start a sentence with a capital without being a name.
_STARTERS = set("""
the a an at then later after before by in on from nothing it there this that today tonight
around someone somebody no one my we he she they so but and still most just when while for of to
with as all every again once first last finally otherwise back out near nobody something everything
what which who if not also only both each some any many few several now yet meanwhile eventually
afterwards earlier overnight morning evening night mostly quiet quite another its i'm i've i'd
between until since about over under inside outside nearby here where how why
""".split())
_TOKEN = re.compile(r"\d+(?:[.:]\d+)?|[A-Za-z][A-Za-z'’-]*")


def _numbers(text: str) -> set[str]:
    out = set(re.findall(r"\d+(?:[.:]\d+)?", text))
    out |= {n.split(".")[0] for n in out if "." in n}          # "12.4" also allows "12"
    out |= {n.split(":")[0].lstrip("0") or "0" for n in out if ":" in n}  # "09:40" allows "9"
    return out


def supported(sentence: str, evidence: str, names: list[str]) -> bool:
    """Every time, number and name in `sentence` appears in `evidence`."""
    ev_lower = evidence.lower()
    ev_numbers = _numbers(evidence)
    ev_words = set(re.findall(r"[a-z][a-z'’-]*", ev_lower))
    known = {n.lower() for n in names}
    for n in re.findall(r"\d+(?:[.:]\d+)?", sentence):
        if n not in ev_numbers:
            return False
    tokens = _TOKEN.findall(sentence)
    for i, tok in enumerate(tokens):
        low = tok.lower().strip("'’")
        if low in _NUMBER_WORDS and _NUMBER_WORDS[low] not in ev_numbers and low not in ev_words:
            return False
        if low in known and low not in ev_words:
            return False
        if tok[:1].isupper() and tok not in ("I", "I'm", "I've", "I'd", "I'll"):
            if i == 0 and low in _STARTERS:
                continue
            if low not in ev_words:
                return False
    return True


def _evidence(day: dict) -> tuple[str, dict[int, str]]:
    """The header (date and totals) and one line per timeline item, keyed by its number."""
    d = Date.fromisoformat(day["date"])
    s = day["stats"]
    awake_min = int(s["awake_s"] // 60)
    awake = f"{awake_min // 60} h {awake_min % 60} min" if awake_min >= 60 else f"{awake_min} min"
    def n(count: int, one: str, many: str) -> str:
        return f"{count} {one if count == 1 else many}"

    header = (f"{d:%A} {d.day} {d:%B}. Totals: drove {s['distance_m']} m; awake {awake}; "
              f"{n(s['people'], 'person', 'people')} seen; {n(s['new_things'], 'new thing', 'new things')}; "
              f"{n(s['conversations'], 'conversation', 'conversations')}; battery used {s['battery_used']}%.")
    lines: dict[int, str] = {}
    for i, item in enumerate(day["timeline"], 1):
        lines[i] = f"{time.strftime('%H:%M', time.localtime(item['ts']))} {item['text']}"
    return header, lines


def _plain(day: dict, written_at: float, why: str) -> dict:
    """The timeline itself, as the entry."""
    paragraphs, chunk = [], []
    for item in day["timeline"]:
        text = item["text"].rstrip()
        text += "" if text.endswith((".", "!", "?")) else "."
        chunk.append({"text": f"{time.strftime('%H:%M', time.localtime(item['ts']))} {text}", "cite": item["cite"]})
        if len(chunk) == 4:
            paragraphs.append(chunk)
            chunk = []
    if chunk:
        paragraphs.append(chunk)
    return _entry(day, "What I logged", paragraphs, written_at, fallback=why)


def _entry(day: dict, title: str, paragraphs: list[list[dict]], written_at: float, dropped: int = 0,
           fallback: str = "") -> dict:
    out = []
    for sentences in paragraphs:
        cites = sorted({s["cite"] for s in sentences if s.get("cite")})
        out.append({"text": " ".join(s["text"] for s in sentences), "cites": cites,
                    "sentences": [{"text": s["text"], "cite": s.get("cite") or None} for s in sentences]})
    return {"date": day["date"], "title": title, "paragraphs": out, "cites": day["cites"],
            "stats": day["stats"], "timeline": day["timeline"], "written_at": written_at,
            "dropped": dropped, "fallback": fallback}


def _groups(lines: dict[int, str]) -> list[list[int]]:
    """The log's line numbers in up to MAX_GROUPS runs, in order. A long day keeps what happened
    (events, visits) ahead of first sightings, which there can be dozens of."""
    numbers = list(lines)
    room = MAX_GROUPS * LINES_PER_GROUP
    if len(numbers) > room:
        events = [n for n in numbers if " First saw " not in f" {lines[n]}"]
        firsts = [n for n in numbers if n not in events]
        numbers = sorted((events + firsts)[:room])
    if not numbers:
        return []
    size = math.ceil(len(numbers) / min(MAX_GROUPS, math.ceil(len(numbers) / LINES_PER_GROUP)))
    return [numbers[i:i + size] for i in range(0, len(numbers), size)]


def _notes(numbers: list[int], lines: dict[int, str]) -> str:
    """The group's log lines as notes, one per minute: "21:02 First saw a mug (study); Left the
    dock". One time per note keeps the model from filing two minutes under the first."""
    by_time: dict[str, list[str]] = {}
    for n in numbers:
        at, _, what = lines[n].partition(" ")
        # "(study)" reads as a note to self and comes back as one; "in the study" comes back as prose.
        by_time.setdefault(at, []).append(re.sub(r" \(([^()]+)\)$", r" in the \1", what))
    return "\n".join(f"{at} {'; '.join(whats)}" for at, whats in by_time.items())


def _sentences(text: str) -> list[str]:
    text = " ".join(str(text or "").replace("*", "").split())
    return [s.strip() for s in _SENTENCE_END.split(text) if len(s.strip()) > 2][:4]


def _drawn_from(sentence: str, numbers: list[int], lines: dict[int, str]) -> list[int]:
    """The log lines a sentence is about: those whose time it gives; with no time in it, those
    it shares a telling word with."""
    times = set(_TIME.findall(sentence))
    if times:
        return [n for n in numbers if lines[n].split(" ", 1)[0] in times]
    words = set(_WORD.findall(sentence.lower())) - _COMMON
    return [n for n in numbers if words & (set(_WORD.findall(lines[n].lower())) - _COMMON)]


def _title(stats: dict) -> str:
    """From the day's numbers: "2 people, 6 new things, 12.4 m"."""
    parts = []
    if stats.get("people"):
        parts.append(f"{stats['people']} {'person' if stats['people'] == 1 else 'people'}")
    if stats.get("new_things"):
        parts.append(f"{stats['new_things']} new {'thing' if stats['new_things'] == 1 else 'things'}")
    if stats.get("distance_m"):
        parts.append(f"{stats['distance_m']} m")
    return ", ".join(parts) or "What I logged"


def write_entry(date: str, memory: Store, model: Any) -> dict:
    """Write (or rewrite) the entry for `date` (YYYY-MM-DD) and store it. Returns the
    GET /api/diary shape."""
    day = memory.day_evidence(date)
    now = time.time()
    s = day["stats"]
    if not day["timeline"] and not s["distance_m"] and not s["conversations"]:
        d = Date.fromisoformat(date)
        return {"date": date, "empty": True, "line": f"Nothing to report for {d:%A} {d.day} {d:%B}.",
                "stats": s, "timeline": [], "cites": [], "written_at": now}

    header, lines = _evidence(day)
    cite_of = {i: item["cite"] for i, item in enumerate(day["timeline"], 1)}
    names = memory.known_names()
    kept: list[list[dict]] = []
    dropped = answered = 0
    # One paragraph per group of log lines, then one for the day's totals.
    vocab = set(_WORD.findall(" ".join(lines.values()).lower())) - _COMMON
    for numbers in [*_groups(lines), []]:
        notes = _notes(numbers, lines) if numbers else header
        try:
            raw = model.write(SYSTEM, f"Notes:\n{notes}\n\n{ASK}", max_tokens=160)
        except Exception:  # noqa: BLE001 — a bad answer means the plain timeline, not an error
            raw = ""
        good = []
        for text in _sentences(raw):
            answered += 1
            source = _drawn_from(text, numbers, lines)
            evidence = header + " " + " ".join(lines[n] for n in source)
            # A thing from the day's log may only be mentioned next to its own time: "at 21:02
            # the cat crossed the hallway" is wrong if the cat's line says 21:31.
            moved = (set(_WORD.findall(text.lower())) & vocab) - set(_WORD.findall(evidence.lower()))
            if not moved and supported(text, evidence, names):
                good.append({"text": text, "cite": next((cite_of[n] for n in source if cite_of.get(n)), None)})
            else:
                dropped += 1
        if good:
            kept.append(good)
    if not kept:
        entry = _plain(day, now, "nothing the model wrote could be checked" if answered else "the model gave no entry")
    else:
        entry = _entry(day, _title(s), kept, now, dropped)
    memory.save_diary(date, entry)
    return entry


def read_entry(date: str, memory: Store) -> dict:
    """GET /api/diary: the stored entry, or the empty shape with today's numbers."""
    entry = memory.diary(date)
    if entry:
        return entry
    day = memory.day_evidence(date)
    return {"date": date, "empty": True, "stats": day["stats"], "timeline": day["timeline"], "cites": day["cites"]}
