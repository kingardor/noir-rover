"""Wake-word matching, ported from the desk robot.

Speech-to-text writes a spoken name differently almost every time, and a wake word that works
four times in five is worse than none, because the failures are silent. So a token is judged
by how it sounds, not by a literal compare, and only near the start of the utterance: "Noir,
turn left" is an address, "I watched a film noir" is not.

"Noir" is short and sits next to ordinary words ("no", "nor", "north", "Nora"), so plain
string similarity is not enough: "nwar" and "noir" share only two letters. Each token is also
reduced to a sound key (oi/oa/ua → wa, a trailing silent e dropped, doubles collapsed), and
"noir", "noire", "nwar", "nuar" and "no-are" all come out as "nwar". Two separate words are
only joined from a short list of known splits ("no are"), never freely: "now are you" and
"nor are they" are sentences, not his name.

Pure and string-only: testable without audio, a model or a socket.
"""

from __future__ import annotations

import re
import unicodedata
from difflib import SequenceMatcher

#: Spelling similarity that also counts as the name (for longer custom wake words, and
#: "noire" / "noirr" style variants). Short names sit close to ordinary words, so the near
#: misses, the position limit and the sound key do as much of the work as this.
WAKE_SIMILARITY = 0.78
#: How far in the name may appear: "Noir, ...", "Hey Noir, ...", "OK so Noir ...".
WAKE_MAX_TOKEN_INDEX = 2
_PREFIXES = {"hey", "ok", "okay", "hi", "high", "hello", "yo", "um", "uh", "oh", "so", "no"}
#: Real words that come close to "noir" and are never meant as his name.
_NEAR_MISSES = {"no", "nor", "north", "nora", "noah", "noor", "nour", "nori", "noise", "noisy", "noon", "now", "know",
                "near", "nair", "moir", "nowhere", "norah", "noirs", "newer"}
#: How lfm3-omni actually writes "Noir" when it mishears it (measured on its own voices: "Nor
#: drive forward", "Hey, Noor, what do you see", "Noah. Stop."). Each is also a real word or a
#: name, so it only counts when it is plainly used to address him: first (after a "hey"), and
#: followed by punctuation or by a word that can't continue a sentence ("Nor drive forward"
#: is him; "Nor are they", "Noah is here" are not).
_HEARD_AS_NOIR = {"nor", "noor", "noah", "nour", "nuar"}
#: "Noir, drive forward" also comes back as "Now, drive forward" (measured: the same clip gives
#: "Nor drive" or "Now, drive" depending on a few milliseconds of silence around it). "Now" opens
#: plenty of ordinary sentences, so it needs more than the others: a pause written after it AND a
#: next word that starts a request, not a statement ("Now, I think", "Now, let's go").
_HEARD_WITH_A_PAUSE = {"now"}
_STARTS_A_STATEMENT = {"let", "let's", "lets", "there", "then", "here", "that's", "what's", "it's", "i'm", "we're",
                       "i'll", "we'll", "back", "listen", "look"}
_CONTINUES = {"are", "is", "was", "were", "do", "does", "did", "have", "has", "had", "will", "would", "can", "could",
              "should", "shall", "am", "i", "and", "or", "the", "a", "an", "of", "to", "in", "on", "at", "that", "this",
              "it", "he", "she", "we", "they", "you", "my", "his", "her", "its", "our", "their", "for", "with", "but",
              "nor", "not", "if", "so", "as", "be", "been"}
#: How speech-to-text splits "Noir" into two words. Only these pairs are joined; "no are" is
#: not among them, because "No, are you sure?" is a sentence ("no-are", one token, is fine).
_SPLITS = {("nwa", "are"), ("nwa", "r"), ("n", "war")}

_TOKEN = re.compile(r"[a-z']+(?:-[a-z']+)*")
_APOSTROPHES = str.maketrans({"’": "'", "‘": "'", "ʼ": "'"})


def _normalise(text: str) -> str:
    folded = unicodedata.normalize("NFKD", text.translate(_APOSTROPHES))
    return "".join(ch for ch in folded if not unicodedata.combining(ch))


def tokens(text: str) -> list[str]:
    return _TOKEN.findall(_normalise(text).lower())


def sound_key(word: str) -> str:
    """A rough pronunciation key: "noir", "noire", "nwar", "nuar", "no-are" → "nwar"."""
    w = re.sub(r"[^a-z]", "", word.lower())
    w = re.sub(r"^kn", "n", w)
    w = re.sub(r"(.)\1+", r"\1", w)            # noirr → noir, nwaar → nwar
    w = re.sub(r"(?<=[a-z]{3})e$", "", w)      # noire → noir
    w = re.sub(r"ah(?=r|$)", "a", w)          # nwahr → nwar
    w = re.sub(r"(oi|oa|ua|owa|wa)", "wa", w)  # noir → nwar, no-are → nware
    w = re.sub(r"(?<=r)e$", "", w)             # nware → nwar
    return w


class WakeMatcher:
    def __init__(self, names: list[str]) -> None:
        self.names = [n.lower().strip() for n in names if n.strip()] or ["noir"]
        self._keys = {sound_key(n) for n in self.names}

    def similarity(self, token: str) -> float:
        return max(SequenceMatcher(None, token.replace("-", ""), n).ratio() for n in self.names)

    def is_name(self, token: str) -> bool:
        if token in self.names:
            return True
        # A possessive is a reference, not an address: "Noir's battery is low".
        if token.endswith("'s") or token in _NEAR_MISSES:
            return False
        if sound_key(token) in self._keys:
            return True
        if len(token) < 4 or all(abs(len(token) - len(n)) > 2 for n in self.names):
            return False
        return self.similarity(token) >= WAKE_SIMILARITY

    def is_pair(self, a: str, b: str) -> bool:
        """Two words that are the name split apart: only the known splits of each name."""
        if (a, b) in _SPLITS and "noir" in self.names:
            return True
        joined = a + b
        return any(len(n) >= 6 and n == joined for n in self.names)

    def _misheard(self, tok: str, toks: list[str], i: int, text: str) -> bool:
        """A known mishearing of "Noir", used to address him (see _HEARD_AS_NOIR)."""
        if "noir" not in self.names or any(t not in _PREFIXES for t in toks[:i]):
            return False
        paused = bool(re.match(rf"^\W*(?:[a-z']+\W+){{{i}}}{re.escape(tok)}\s*[,.!?:;]", _normalise(text).lower()))
        if tok in _HEARD_WITH_A_PAUSE:
            return (paused and i + 1 < len(toks) and toks[i + 1] not in _CONTINUES
                    and toks[i + 1] not in _STARTS_A_STATEMENT)
        if tok not in _HEARD_AS_NOIR:
            return False
        return paused or (i + 1 < len(toks) and toks[i + 1] not in _CONTINUES)

    def match(self, text: str) -> str | None:
        """The command with the name cut off, or None if he was not addressed.

        "" is meaningful: "Noir?" alone is a summons with nothing attached."""
        toks = tokens(text)
        index = last = None
        for i, tok in enumerate(toks[: WAKE_MAX_TOKEN_INDEX + 1]):
            if self.is_name(tok) or self._misheard(tok, toks, i, text):
                index = last = i
                break
            if i + 1 < len(toks) and self.is_pair(tok, toks[i + 1]):
                index, last = i, i + 1
                break
            if tok not in _PREFIXES:
                break
        if index is None:
            return None
        name = r"[^a-z']+".join(re.escape(t) for t in toks[index: last + 1])
        normal = _normalise(text)
        m = re.search(rf"\b{name}(?![a-z'])", normal, flags=re.IGNORECASE)
        if m is None:
            return ""
        # Cut from the original text (accents intact) at the offset covering the match.
        ends, total = [], 0
        for ch in text:
            total += len(_normalise(ch))
            ends.append(total)
        cut = next((i + 1 for i, e in enumerate(ends) if e >= m.end()), len(text))
        return text[cut:].lstrip(" ,.!?;:-").strip()

    def nearest(self, text: str) -> float:
        """Best similarity among the first few tokens. The Lab flags ignored speech that came
        close, which is how a threshold that's too strict shows itself."""
        toks = tokens(text)[: WAKE_MAX_TOKEN_INDEX + 2]
        return max((1.0 if sound_key(t) in self._keys else self.similarity(t) for t in toks if len(t) >= 2),
                   default=0.0)
