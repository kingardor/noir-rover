"""The harness: what makes lfm3-omni (a small model) a dependable rover.

A single call asking a small model to stay in character, pick a mood, write a line AND
decide what to do asks too much at once. So each turn is split into narrow calls, ported from
the desk robot that reached 98% on its behaviour evals with the same model:

- plan  · what to DO, as three planners that run in parallel, each a fixed choice from a list:
          wheels (a sequence of drive, slide, turn), skills (one pick: look, recall, who is
          here, a mission, learning a face) and tools (timers, facts, maths, chance, volume).
          Temperature 0, each with its own prompt and few-shot turns, and the previous request
          when the user refers back. Each pick must have evidence in the user's words.
- mood  · one word for how he takes it, in parallel with the planners.
- speak · the line only, written AFTER everything ran, knowing what actually happened: the
          wheels' results, what the camera saw, what memory found, the tools' answers. No example
          replies: the model copied them out as text.

Then guards on the line. A number, a time or a person's name in it must come from a result,
the scene, memory or the user's own words; a move that stopped short has to be reported as
such; no promises a rover can't keep. A failed line gets one retry with a nudge, and if the
retry fails too, a plain sentence built from the results is said instead.

System prompts are constants: anything that changes per turn (the clock, the battery, what
he knows about you) goes in one system message after the conversation, just before the
user's words, so everything ahead of it is a cached prefix Ollama can reuse.
"""

from __future__ import annotations

import json
import re
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from difflib import SequenceMatcher
from typing import Callable

from src import tools
from src.tools import MAX_STEP_DEG, MAX_STEP_M, MOVES, said_angles, said_distances

# ── The lists the planners choose from ──────────────────────────────────────

WHEELS = ("none", "forward", "back", "slide_left", "slide_right", "turn_left", "turn_right", "stop")
SKILLS = ("none", "look", "recall", "who_is_here", "follow", "patrol", "look_around", "go_home", "sentry",
          "detective", "hide_and_seek", "stop_mission", "remember_person")
#: The skills that are missions: once started they run on their own until they end or are stopped.
MISSION_SKILLS = ("follow", "patrol", "look_around", "go_home", "sentry", "detective", "hide_and_seek")
TOOLS = ("none", "set_timer", "cancel_timer", "check_timers", "remember", "forget", "calculate", "flip_coin",
         "roll_dice", "pick_number", "volume_up", "volume_down")
MOODS = ("neutral", "curious", "amused", "dry", "pleased", "concerned", "sorry", "alert")

MAX_WHEEL_STEPS = 4
DEFAULT_M = 0.5
DEFAULT_DEG = 90.0
MAX_HISTORY_TURNS = 10
MAX_WORDS = 32


def _plan_schema(allowed, most: int) -> dict:
    return {
        "type": "object",
        "properties": {
            "actions": {
                "type": "array",
                "maxItems": most,
                "items": {
                    "type": "object",
                    "properties": {
                        "do": {"type": "string", "enum": list(allowed)},
                        "amount": {"type": "number"},
                        "text": {"type": "string"},
                    },
                    "required": ["do", "amount", "text"],
                },
            }
        },
        "required": ["actions"],
    }


WHEELS_SCHEMA = _plan_schema(WHEELS, MAX_WHEEL_STEPS)
#: One skill per message, as a single choice. Asked for a list, the model leaned hard towards
#: the empty one ("What do you see?" planned nothing); one pick with "none" among the options
#: got 35 of 40 probe questions right where the list got 24.
SKILLS_SCHEMA = {"type": "object", "properties": {"do": {"type": "string", "enum": list(SKILLS)},
                                                  "text": {"type": "string"}}, "required": ["do", "text"]}
TOOLS_SCHEMA = _plan_schema(TOOLS, 3)
MOOD_SCHEMA = {"type": "object", "properties": {"mood": {"type": "string", "enum": list(MOODS)}},
               "required": ["mood"]}
SPEAK_SCHEMA = {"type": "object", "properties": {"mood": {"type": "string", "enum": list(MOODS)},
                                                 "say": {"type": "string"}},
                "required": ["mood", "say"]}

WHEELS_PROMPT = """You control the wheels of a small rover that drives on the floor. It has mecanum wheels: it can drive forward and back, slide sideways left and right without turning, and turn on the spot. Read the user's message and list the wheel moves it asks for, in order, at most four. Each item has "do", "amount" and "text" (use "" for text).

- forward / back: amount = metres (a little = 0.2, a bit = 0.3, plain forward = 0.5, far = 1.5).
- slide_left / slide_right: move sideways without turning. amount = metres.
- turn_left / turn_right: turn on the spot. amount = degrees (a turn = 90, turn around = 180 in ONE turn, a full circle = 360).
- stop: stop moving now.

Ignore everything that isn't a wheel move (looking, questions, following someone, patrols, going home to the dock, timers, chat): those are handled elsewhere. If no wheel move is asked for, return an empty list. If a previous request is shown, "again", "more" or "the other way" refer to it."""

WHEELS_SHOTS: list[tuple[str, list[tuple]]] = [
    ("Hi there!", []),
    ("What do you see?", []),
    ("Drive forward half a metre.", [("forward", 0.5)]),
    ("Come here.", [("forward", 0.5)]),
    ("Back up a bit.", [("back", 0.3)]),
    ("Slide to your left 20 centimetres.", [("slide_left", 0.2)]),
    ("Scoot right a little.", [("slide_right", 0.2)]),
    ("Turn left.", [("turn_left", 90)]),
    ("Turn around.", [("turn_right", 180)]),
    ("Rotate 45 degrees to the right, then go forward a metre.", [("turn_right", 45), ("forward", 1)]),
    ("Spin in a full circle.", [("turn_left", 360)]),
    ("Move forward a little, slide left 30 cm and turn right.", [("forward", 0.2), ("slide_left", 0.3),
                                                                  ("turn_right", 90)]),
    ("Follow me.", []),
    ("Go back to your dock.", []),
    ("Have you seen my keys?", []),
    ("Patrol the hallway.", []),
    ("Have a look around the room.", []),
    ("Set a timer for 3 minutes.", []),
    ("Who's in the room?", []),
    ("Stop moving!", [("stop",)]),
    ("Face away from me.", [("turn_right", 180)]),
    ("Turn around and tell me what you see.", [("turn_right", 180)]),
    ("Drive forward a bit and look around.", [("forward", 0.3)]),
    ('(Previous request: "Turn left." It did: turn_left 90.) Again.', [("turn_left", 90)]),
    ('(Previous request: "Move back a bit." It did: back 0.3.) A little more.', [("back", 0.2)]),
    ('(Previous request: "Turn right." It did: turn_right 90.) Now the other way.', [("turn_left", 90)]),
]

SKILLS_PROMPT = """You pick what a small rover does with its camera, its memory and its missions to answer the user. Answer with one "do" and its "text" ("" when it doesn't apply), or "none".

- look: a question about what the camera sees right now (what's in front of you, what colour, how many, is the door open, read this). text = the question.
- recall: a question about something seen before: have you seen, where is, where did I leave, when did you last see, what was next to it. text = the thing or person, in a few words.
- who_is_here: who is in the room or in view right now.
- follow: follow someone. text = their name if one is given, else "".
- patrol: drive a saved patrol route. text = the route name if one is given, else "".
- look_around: turn on the spot and take in the whole room.
- go_home: go back to the dock or charger.
- sentry: keep watch over the room while nobody is around, and report what changes.
- detective: drive a round, say what he finds out loud and write it down. text = the route name if one is given, else "".
- hide_and_seek: a game: he counts, then searches the room for the player.
- stop_mission: stop whatever of these is running: following, a patrol, looking around, going home, keeping watch, a detective round, the game.
- remember_person: the user introduces someone or themselves so the rover learns their face. text = the name.

Plain wheel moves (forward, turn, slide), timers, maths, facts about the user and chat need none of these: answer "none". If a previous request is shown, a short follow-up ("and my keys?", "where was he?") continues it. If something is shown as running now, "stop", "enough" or "never mind" mean stop_mission."""

SKILLS_SHOTS: list[tuple[str, list[tuple]]] = [
    ("Hi!", []),
    ("What's in front of you?", [("look", 0, "What's in front of you?")]),
    ("What colour is the mug on the floor?", [("look", 0, "What colour is the mug on the floor?")]),
    ("How many cups are on the table?", [("look", 0, "How many cups are on the table?")]),
    ("Can you read the label?", [("look", 0, "Can you read the label?")]),
    ("Turn around and tell me what you see.", [("look", 0, "What do you see?")]),
    ("Have you seen my keys?", [("recall", 0, "keys")]),
    ("Where did I leave my glasses?", [("recall", 0, "glasses")]),
    ("When did you last see Bob?", [("recall", 0, "Bob")]),
    ("Who's here?", [("who_is_here",)]),
    ("Is anyone in the room?", [("who_is_here",)]),
    ("Follow me.", [("follow", 0, "")]),
    ("Follow Alice.", [("follow", 0, "Alice")]),
    ("Patrol the hallway route.", [("patrol", 0, "hallway")]),
    ("Go on patrol.", [("patrol", 0, "")]),
    ("Have a look around the room.", [("look_around",)]),
    ("Go back to your dock.", [("go_home",)]),
    ("Your battery's low, go and charge.", [("go_home",)]),
    ("Keep watch while I'm at work.", [("sentry",)]),
    ("Go into sentry mode.", [("sentry",)]),
    ("Guard the house.", [("sentry",)]),
    ("Do a detective round.", [("detective", 0, "")]),
    ("Investigate the flat and tell me what you find.", [("detective", 0, "")]),
    ("Let's play hide and seek.", [("hide_and_seek",)]),
    ("Count to twenty, then come and find me.", [("hide_and_seek",)]),
    ("Stop following me.", [("stop_mission",)]),
    ("(Running now: patrol.) Okay, that's enough.", [("stop_mission",)]),
    ("(Running now: sentry.) I'm home, you can stand down.", [("stop_mission",)]),
    ("(Running now: go_home.) Never mind, stay where you are.", [("stop_mission",)]),
    ("(Running now: follow.) What's the time?", []),
    ("What was next to the lamp?", [("recall", 0, "lamp")]),
    ("What did you see near the sofa?", [("recall", 0, "sofa")]),
    ('(Previous request: "Where\'s my bag?" It did: recall "bag".) And my charger?', [("recall", 0, "charger")]),
    ('(Previous request: "When did you last see Alice?" It did: recall "Alice".) And where was she?',
     [("recall", 0, "Alice")]),
    ("This is Bob.", [("remember_person", 0, "Bob")]),
    ("I'm Alice, remember my face.", [("remember_person", 0, "Alice")]),
    ("Drive forward a metre.", []),
    ("Turn left.", []),
    ("Set a timer for five minutes.", []),
    ("What's 6 times 7?", []),
    ("Remember that I like jazz.", []),
    ("What's my name?", []),
    ("How far away is the wall?", []),
    ("Tell me about yourself.", []),
]

TOOLS_PROMPT = """You pick the tools a small rover uses to answer the user. Each item has "do", "amount" and "text" (use 0 and "" when they don't apply).

- set_timer: amount = seconds, text = what it's for ("" if not said). Reminders "in N minutes" are timers too.
- check_timers: how long is left. cancel_timer: text = which one ("all" for all, "" for the only one).
- remember: the user tells you something about themselves worth keeping (asked to remember, or big news). text = the fact, about them ("They like jazz", "Their cat is called Mochi").
- forget: text = what to forget.
- calculate: arithmetic on numbers the user gives. text = the expression ("6*7", "15% of 80", "sqrt(81)", "8-3"). General knowledge questions are not calculations.
- flip_coin. roll_dice: amount = sides (6 if not said). pick_number: amount = the top of the range.
- volume_up / volume_down: louder or quieter.

Questions ABOUT what you remember ("what's my name?"), moving, looking, finding things, chat and opinions need no tool: return an empty list. If a previous request is shown, "that" may refer to its result."""

TOOLS_SHOTS: list[tuple[str, list[tuple]]] = [
    ("Hi!", []),
    ("Set a timer for 3 minutes for the kettle.", [("set_timer", 180, "kettle")]),
    ("Remind me in 45 seconds to stretch.", [("set_timer", 45, "stretch")]),
    ("How much time is left?", [("check_timers",)]),
    ("Cancel the kettle timer.", [("cancel_timer", 0, "kettle")]),
    ("Cancel my timer.", [("cancel_timer", 0, "")]),
    ("What's 6 times 7?", [("calculate", 0, "6*7")]),
    ("If a pizza has 8 slices and we eat 3, how many are left?", [("calculate", 0, "8-3")]),
    ("Remember that I like jazz.", [("remember", 0, "They like jazz")]),
    ("My cat is called Mochi, remember that.", [("remember", 0, "Their cat is called Mochi")]),
    ("How many legs does a spider have?", []),
    ("I'm so tired today.", []),
    ("What's my name?", []),
    ("Forget that I like jazz.", [("forget", 0, "jazz")]),
    ("Flip a coin.", [("flip_coin",)]),
    ("Roll a 12-sided die.", [("roll_dice", 12)]),
    ("Pick a number from 1 to 50.", [("pick_number", 50)]),
    ("I can't hear you.", [("volume_up",)]),
    ("Speak up a bit.", [("volume_up",)]),
    ("Too loud!", [("volume_down",)]),
    ("Drive forward a bit and turn left.", []),
    ("Have you seen my keys?", []),
    ("What's the weather like?", []),
    ('(Previous request: "What\'s 6 times 7?" It did: calculate "6*7".) Now add 10 to that.',
     [("calculate", 0, "6*7+10")]),
]

MOOD_PROMPT = """You pick the mood of Noir, a small rover with a detective's patience, reacting to what the user just said. Choose the one that fits best: neutral, curious (questions, things to look at or find), amused (jokes, teasing), dry (being bossed around, chores, rudeness), pleased (praise, thanks, good news), concerned (bad news, danger, a low battery), sorry (an apology is due), alert (urgent: stop, danger, someone at the door)."""

MOOD_SHOTS = [("Hi there!", "neutral"), ("You're the best rover ever.", "pleased"), ("Tell me a joke.", "amused"),
              ("You're useless.", "dry"), ("What's that on the floor?", "curious"), ("Watch out, stairs!", "alert"),
              ("Set a timer for ten minutes.", "neutral"), ("My day was awful.", "concerned")]

SPEAK_RULES = """You are Noir; the user is a human, whom you call "you" (never "Noir"). Answer as JSON with a mood and what you say out loud. "say" is one or two short sentences, in your own words, never a copy of the user's words.
You are a small rover on the floor of one room. You can drive, slide sideways and turn, look through your camera, remember what you have seen, recognise people you have been introduced to, follow someone, patrol a saved route, go back to your dock, set timers and remember what the user tells you. You have no arms: you cannot fetch, carry, push or pick up anything, open doors, climb stairs or leave this room, so never promise to.
Your wheels, camera and tools run before you speak. The note after the user's words says what actually happened: report exactly that, with its real numbers. If a move stopped short, was refused or failed, say so plainly. Never claim to have seen, moved or found anything the note doesn't say. If you haven't seen something, say so.
You have NO internet: you cannot know the weather, news, sports or prices, so say so instead of guessing.
A question gets an answer, not an acknowledgement. When the user tells you something, respond to what they mean in your own words: never say their words back to them, and never repeat your own earlier lines. Say each thing once. If they are rude, stay calm and dry: don't swear back, don't sulk."""

RESULTS_NOTE = "What happened, which you must state clearly with its exact numbers: {results}."
DID_NOTE = "What your wheels did just now: {did}. Mention it briefly if it fits; don't repeat the instruction or list the steps."
SCENE_NOTE = "What your camera saw just now: {scene}. Answer from this only; it is what YOU see, from the floor."
MEMORY_NOTE = ("You saved this about the user: {facts}. Acknowledge it briefly only if they asked you to remember it; "
               "otherwise just answer what they said.")
FOLLOW_NOTE = "(Answer in one or two short sentences.)"
RETRY_NOTE = "Your last draft {why}. Write a fresh line as Noir, in your own words."
FALLBACK = ("neutral", "Say that again?")
NO_MODEL = ("sorry", "I can't think right now. The model isn't answering.")


#: Example replies used to sit here as few-shot turns, and lfm3-omni copied them out as text:
#: asked who he was, he recited the example's answer word for word; "I'm still here when you
#: need something" came back as a tic on unrelated lines; a refused move was reported in the
#: words of the example that got 0.3 m in. So there are none. The persona and the rules say
#: how he talks, the note after the user's words says what happened, and the checks below hold
#: the line to it. Both lists stay, empty, so the two checks that guard against copied examples
#: go on working if examples are ever tried again.
SPEAK_SHOTS: list[tuple[str, str, str]] = []

#: Things that only exist in the examples above, which a small model borrows into unrelated
#: lines. Keep this in step with SPEAK_SHOTS.
_EXAMPLE_THINGS: set[str] = set()

_SLIP = re.compile(r"\b(language model|ai assistant|as an ai|liquid ?ai|lfm|qwen|alibaba|openai|chatbot)\b", re.I)
#: A time of day: "7:05", "7:05 pm", "7.05 pm", "7 pm". A bare "0.75" is a decimal (and is
#: checked as one): read as a clock it failed every line that reported a distance.
_CLOCK = re.compile(r"(?<![\d.])(\d{1,2}):([0-5]\d)(?![\d])|(?<![\d.])(\d{1,2})\.([0-5]\d)\s*[ap]\.?m\b|"
                    r"\b(\d{1,2})\s?(?:am|pm|a\.m\.|p\.m\.|o'clock)", re.I)
_SENTENCE = re.compile(r"(?<=[.!?])\s+")

#: A tool, skill or move only runs if the user's own words give some evidence for it. The
#: planners, like any small model, sometimes add a coin flip, a patrol or a drive nobody asked for.
EVIDENCE = {
    # wheels
    "forward": r"forward|ahead|closer|come|go\b|drive|move|toward|advance|approach|metre|meter|\bcm\b|centimet|"
               r"step|further|nearer|on\b|again|more|other way|opposite|feet|foot|inch",
    "back": r"back|reverse|retreat|away|backward|metre|meter|\bcm\b|centimet|again|more|other way|opposite",
    "slide_left": r"slide|sideways|strafe|left|side|shift|scoot|crab|other way|opposite|again|more",
    "slide_right": r"slide|sideways|strafe|right|side|shift|scoot|crab|other way|opposite|again|more",
    "turn_left": r"turn|rotate|spin|face|around|round|left|degree|pivot|circle|other way|opposite|again|more",
    "turn_right": r"turn|rotate|spin|face|around|round|right|degree|pivot|circle|other way|opposite|again|more",
    "stop": r"stop|halt|freeze|wait|hold|enough|whoa",
    # skills
    "look": r"see|look|what('s| is| are)? (in front|ahead|there|that|this|on the)|show|colou?r|how many|camera|"
            r"read|in front|around you|holding|wearing|is (it|the|there)|are (there|the)|describe|view|spot",
    "recall": r"seen|saw|where|when did|when was|last time|remember seeing|spotted|noticed|find|lost|left my|misplac|"
              r"has (\w+ )?been|was (\w+ )?here|did (\w+ )?come|next to|near|beside|what was (with|by|on|under)",
    "who_is_here": r"who|anyone|anybody|someone|somebody|people|person|in the room|in view|recogni|alone|company",
    "follow": r"follow|come with|after me|track|tail|keep up|with me",
    "patrol": r"patrol|route|rounds|beat|circuit",
    "look_around": r"look around|look round|scan|360|survey|around the room|round the room|check the room|sweep|"
                   r"look about|have a look|take a look",
    "go_home": r"home|dock|charg|base|bed|battery",
    "sentry": r"sentry|guard|keep (a )?watch|watch (over|the)|stand watch|keep an eye|look after|lookout|on duty",
    "detective": r"detective|investigat|inspect|case|clues?|snoop|find out|report back|what you find",
    "hide_and_seek": r"hide|seek|find me|count to|come (and )?(find|look)|ready or not|game",
    "stop_mission": r"stop|quit|\bend\b|cancel|enough|halt|give up|leave (it|me|her|him)|abort|wait|stand down|"
                    r"never ?mind|call it off|stay (there|here|put|where)",
    "remember_person": r"this is|meet|my name|i'?m |i am |call (me|him|her)|remember (me|my face|him|her|his|this|"
                       r"them)|introduc|named|name'?s|learn|face",
    # tools
    "set_timer": r"timer|remind|alarm|\b(in|for) (a |an |\d+|one|two|three|five|ten|half)|minute|second|hour",
    "check_timers": r"timer|left|long|until|remaining|how much time",
    "cancel_timer": r"cancel|stop|delete|clear|remove|never ?mind|turn off|kill",
    "remember": r"\b(remember|make a note|note that|keep in mind|i (?:like|love|hate|prefer|work|live|study)|"
                r"i (?:just )?(?:bought|got|adopted)|my (?:name|favourite|favorite|birthday)|"
                r"my \w+ (?:is named|is called))\b",
    "forget": r"forget|delete|erase|remove|wipe",
    "calculate": r"\d|plus|minus|times|divided|percent|square|root|half|double|twice|how many|how much|sum|total|"
                 r"one|two|three|four|five|six|seven|eight|nine|ten|twelve|hundred|thousand|dozen",
    "flip_coin": r"coin|heads|tails|flip|toss",
    "roll_dice": r"dice|die\b|roll|d\d+",
    "pick_number": r"number|pick|choose|random",
    "volume_up": r"loud|volume|hear|speak up|turn (it |yourself )?up|louder|can't hear|cannot hear|barely",
    "volume_down": r"quiet|volume|soft|loud|down|shh|hush|lower|too much",
}
_ASKS_WHO = re.compile(r"\b(who'?s|who is|who are)\s+(here|there|around|in (the|this) room|in view|with (you|us|me)|"
                       r"home|in front of you)\b|\bwho (can|do) you see\b|"
                       r"\b(is|are) (there )?(any|some)(one|body|people) (here|there|around|in (the|this) room|home|"
                       r"in view|with (you|us))\b", re.I)
_ASKS_WHERE = re.compile(r"\bwhere(?:'s| is| are|'re) (?:my|the|our|your) ([\w ]{2,30}?)\s*[?.!]*$|"
                         r"\b(?:have|did) you (?:seen?|spot(?:ted)?|noticed?) (?:my|the|our|any|a|an) ([\w ]{2,30}?)"
                         r"(?:\s+(?:anywhere|around|about|lately|recently|today|yet|at all))*\s*[?.!]*$|"
                         r"\bwhere did (?:i|we) (?:leave|put|drop) (?:my|the|our) ([\w ]{2,30}?)\s*[?.!]*$", re.I)
#: Words that point back at the previous request, and the short follow-ups that continue it
#: ("And my keys?", "Where was he?").
_NEXT_SUBJECT = re.compile(r"(?:and|what about|how about) (?:my|the|our) ([\w'-]+(?: [\w'-]+){0,3})\s*\?", re.I)
_REFERS_BACK = re.compile(r"\b(again|more|another|that|it|same|other way|opposite|instead|undo|reverse that|"
                          r"he|she|him|her|they|them|those|once more|one more time)\b|"
                          r"^\W*(and|or|what about|how about)\b", re.I)
#: The same thing once more, and nothing else: "Again.", "Okay, try that again.", "One more time."
_ONLY_AGAIN = re.compile(r"^\W*(?:(?:and|now|ok|okay|yes|please|go on)\W+)*(?:(?:do|try|same|repeat)\W+)?"
                         r"(?:(?:that|it|this)\W+)?(?:(?:once|one)\W+)?(?:again|more time|once more|repeat that|same again)"
                         r"(?:\W+please)?\W*$", re.I)
#: The last move, turned around: "Now the other way.", "Undo that.", "Back the way you came."
_OTHER_WAY = re.compile(r"(?:(?:okay|ok|now|please|and|noir|(?:can|could|would|will) you)[ ,]+)*"
                        r"(?:(?:go|turn|move|drive|roll|slide)(?: in)? )?"
                        r"(?:the other way|(?:the )?other direction|(?:the )?opposite (?:way|direction)|"
                        r"undo (?:that|it)|reverse that|back the way you came|back where you were)"
                        r"(?:,? please)?[.!? ]*", re.I)
#: Missions that steer themselves from the moment they start.
_FINDS_ITS_WAY = ("follow", "patrol", "go_home", "detective", "hide_and_seek")
_OPPOSITE = {"forward": "back", "back": "forward", "slide_left": "slide_right", "slide_right": "slide_left",
             "turn_left": "turn_right", "turn_right": "turn_left"}
#: Wheels evidence that only means something next to a previous move.
_BACK_WORDS = re.compile(r"\b(again|more|other way|opposite)\b", re.I)
#: Asking what he did is not asking him to do it: "Did you turn?", "How far did you go?"
_ASKS_ABOUT_PAST = re.compile(r"\b(did|have|had|has|were|was) (you|noir)\b|\b(which way|how far|how much|what|where|"
                              r"why|when) (did|have|were) (you|noir)\b", re.I)
_ASKS_DEEDS = re.compile(r"\bwhat (were|have) you (been )?(doing|done|up to)\b|\bwhat happened\b|\bwhy did you\b",
                         re.I)
#: A mission is running and this asks for it to end.
_ASKS_STOP = re.compile(r"\b(stop|quit|cancel|enough|halt|give up|stand down|abort|never ?mind|call it off|"
                        r"knock it off|leave it|stay (there|here|put|where you are))\b", re.I)

# Classify the words that can authorize a side effect separately from words that
# still matter to conversation and recall. Keep ordinary polite requests intact.
_MENTIONS_ACTION = re.compile(
    r"\b(?:don't|do not|never(?!\s*mind)|not to|shouldn't|should not|rather not|please not|"
    r"(?:can|could|would|will) you (?:please )?not|if|suppose|imagine|hypothetical\w*|"
    r"when (?:i|we) (?:say|ask|tell)|(?:i|we|you|he|she|they) (?:said|asked|told|went|drove|turned|followed|patrolled)|"
    r"(?:used to|would have|could have|should have))\b|"
    r"^\W*(?:(?:hey|noir|please|sorry|okay)[ ,]+)*(?:what|why|how|where|when|which|who|"
    r"is|are|was|were|does|did|have you|do you(?! mind\b)|tell me (?:about|how|why|if|whether)|"
    r"(?:can|could|would|will) you (?:explain|describe|tell me|remember)|"
    r"(?:explain|describe|discuss|say|repeat the words))\b", re.I)
_QUOTED = re.compile(r'"[^"]*"|“[^”]*”|(?<!\w)\'[^\']*\'(?!\w)')
_TIMER_CANCEL = re.compile(r"\b(?:stop|cancel|delete|clear|remove|turn off|kill)\s+"
                           r"(?:(?!and\b|then\b)\w+\s+){0,4}(?:timers?|alarms?|countdowns?|reminders?)\b", re.I)
_DO_ROUNDS = re.compile(r"(?:(?:hey|noir|please|now|(?:can|could|would|will) you)[ ,]+)*"
                        r"(?:do|make|start) your rounds(?:,? please)?[.!? ]*", re.I)
CANCEL_REFERENCE = re.compile(r"(?:(?:hey|noir|wait|just|please|okay|(?:could|can|would|will) you)[ ,]+)*"
                              r"cancel(?: (?:it|that|this)(?: one)?)?"
                              r"(?:(?:[, ]+)(?:please|for me|right now|now|thanks))*[.!? ]*", re.I)
CANCEL_CLARIFY = "What would you like me to cancel?"
_GREETING_PREFIX = re.compile(r"^(?:(?:hey|noir|thanks|sorry|no|i mean|i(?:'m| am) asking you)[ ,.?!]+)*", re.I)


def report_question(text: str) -> str:
    """A direct question about the rover itself, separate from a request to act."""
    question = _GREETING_PREFIX.sub("", text.strip().lower().replace("’", "'")).rstrip(" ?!.")
    if re.fullmatch(r"what(?:'s|s| is) up(?: with you)?|what are you (?:up to|doing)(?: (?:now|right now|today))?"
                    r"|what(?:'s|s| is) (?:happening|going on)(?: with you)?", question):
        return "activity"
    if re.fullmatch(r"what (?:did you (?:just do|do (?:last|just now))|was your last action)", question):
        return "last_action"
    if re.fullmatch(r"(?:how far|which (?:way|direction)) did you (?:just |last )?"
                    r"(?:go|drive|move|travel|turn|roll|back up)|did you (?:just )?"
                    r"(?:turn|move|make it (?:all|the whole way)|finish (?:the|that) move)", question):
        return "last_move"
    return ""


def _directive_clauses(text: str) -> list[str]:
    text = _QUOTED.sub(" ", text).replace("’", "'")
    text = re.sub(r"\b(?:if you (?:don't|do not|wouldn't) mind|if (?:possible|you can))\b,?", "", text, flags=re.I)
    # A question and a subsequent explicit request can share a turn. Keep
    # conditionals and negations together with the actions within their scope.
    clauses = re.split(r"[!?;]+|(?<!\d)\.|\.(?!\d)|\bbut\b|\band (?=tell me about)", text, flags=re.I)
    return [c.strip(" ,") for c in clauses if c.strip(" ,") and not _MENTIONS_ACTION.search(c)
            and not _ASKS_ABOUT_PAST.search(c)]

#: Calling the USER "Noir" ("Good morning, Noir"): the model mirrors the wake word back.
_ADDRESSES_AS_NOIR = re.compile(r"(?<!i'm )(?<!i am )(?<!it's )(?<!me )(?<!called )(?<!name is )"
                                r"(,\s*noir\b|\bnoir\s*,(?!\s*(the|a|your|that)\b)|^(hey|hi|hello|good \w+|thanks|"
                                r"congrats\w*|well|okay|ok|sorry)[ ,]+noir\b)", re.I)
#: Denying what the wheels just did.
_DENIES = re.compile(r"not going anywhere|staying put|stay(ing|ed)? (right )?(here|put)|not moving|didn't move|"
                     r"did not move|won't (move|drive|do|turn|go)|will not|refuse|not (doing|turning|driving) (that|it)|"
                     r"i don't (move|do that)|can't do that|couldn't move", re.I)
#: Claiming a move when nothing moved.
_CLAIMS_MOVE = re.compile(r"\bi (just )?(drove|moved|turned|slid|backed up|rolled|spun|went|reversed|rotated)\b|"
                          r"\bi (just )?(got|made it) [\w.]+ ?(m|cm|metres?|meters?|centimetres?|degrees?)\b|"
                          r"\bi'?m (now )?(driving|moving|turning|rolling|sliding|backing up|spinning|reversing|"
                          r"rotating)\b|\b(driving|moving|turning|rolling|sliding|backing up|spinning) (now|forward|"
                          r"back|left|right)\b|^(turning|driving|moving|rolling|sliding|backing|spinning)\b", re.I)
#: Describing a picture nobody took.
_CLAIMS_SIGHT = re.compile(r"\bi (can )?see (a|an|the|some|two|three|four|\d+|your|someone|somebody|nobody|"
                           r"no one)\b|\bin front of me\b|\bmy camera (shows|sees)\b|\bi'?m looking at\b|"
                           r"\b(no one|no-one|nobody|someone|somebody)('s| is)? (here|around|in view|in the room)\b",
                           re.I)
_ASKS_OUTSIDE = re.compile(r"\b(weather|forecast|rain(ing)?|news|headlines?|stock|price of|score|who won)\b", re.I)
_ADMITS = re.compile(r"internet|online|no idea|don't know|do not know|can't (know|tell|see|check)|cannot|no window|"
                     r"outside|check (your|a|the)|look it up|phone|not connected|offline", re.I)
#: A rover's impossible promises: no arms, no stairs, one room.
_IMPOSSIBLE = re.compile(
    r"\b(i'?ll|i will|let me|i can|i'?m going to|gonna|i'?m on my way to|on it,? i'?ll)\s+(?:go and |go |just )?"
    r"(fetch|bring|carry|grab|hand you|pick (?:it |that |this |them |those |one )?up|pick up|lift|push|"
    r"open (?:the |a |your |that )?(?:door|fridge|window|drawer|cupboard|gate)|unlock|climb|"
    r"go (?:up|down)\s?stairs|head (?:up|down)\s?stairs|go outside|head outside|leave the room|go (?:in)?to the "
    r"(?:kitchen|garden|bedroom|bathroom|office|other room|next room|shop|store)|"
    r"brew|cook|make you|pour|order|buy|call (?:you|someone)|text|email|clean)\b", re.I)
#: Noir is dry, not a pulp detective.
_CARICATURE = re.compile(r"\b(dame|doll(face)?|gumshoe|shamus|sweetheart|toots|see\?|this town|the city never|"
                         r"rain[- ]soaked|owes? me (money|a favou?r)|a guy like me|in my line of work|in this business|"
                         r"like a \w+ (?:who|that) owe[sd]?)", re.I)
_PROFANE_LINE = re.compile(r"\b(fuck\w*|shit\w*|bitch\w*|asshole|bastard|damn)\b", re.I)

#: When two drafts both fail: dry, true, and fine after anything from small talk to an insult.
_COMEBACKS = ["Noted.", "Go on.", "Understood.", "Filed away.", "Hm. Fair enough.", "I'm listening.",
              "Duly noted.", "All right."]


# ── Helpers ─────────────────────────────────────────────────────────────────

def persona_core(persona: str) -> str:
    """The persona minus any action rules or prose examples a user may have added back."""
    keep, skip = [], False
    for line in persona.splitlines():
        header = line.strip()
        if header and header == header.upper() and re.match(r"^[A-Z][A-Z ()]+$", header):
            skip = header.startswith(("YOUR BODY", "EXAMPLES"))
        if not skip:
            keep.append(line)
    return "\n".join(keep).strip()


_WORD = re.compile(r"[a-z0-9']+")
_GREETING = {"hi", "hello", "hey", "good", "morning", "afternoon", "evening", "night", "bye", "goodbye", "thanks",
             "thank", "you", "too", "welcome", "congrats", "congratulations", "sorry", "yes", "no", "okay", "ok", "sure"}
_NUMBER_WORDS = {"zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten", "eleven",
                 "twelve", "fifteen", "twenty", "thirty", "forty", "fifty", "sixty", "ninety", "hundred", "half"}
#: Words any answer shares with its question ("in front of", "on the floor"): a run made only
#: of these is not parroting.
_PLAIN_WORDS = {"in", "front", "of", "on", "the", "a", "an", "to", "at", "is", "it", "me", "you", "i", "and", "there",
                "here", "behind", "next", "near", "by", "under", "floor", "room", "left", "right", "my", "your",
                "this", "that", "from", "with", "for"}
#: Restating a measurement in the user's words ("half a metre") is answering, not parroting.
_MEASURE_WORDS = {"a", "an", "the", "of", "and", "metre", "metres", "meter", "meters", "m", "cm", "centimetre",
                  "centimetres", "degree", "degrees", "minute", "minutes", "second", "seconds", "hour", "hours",
                  "percent", "quarter"}


def _words(text: str) -> list[str]:
    return _WORD.findall(text.lower().replace("’", "'"))


def _content(text: str) -> set[str]:
    return {w for w in _words(text) if len(w) > 2} - {
        "the", "and", "you", "your", "that", "this", "what", "what's", "are", "is", "for", "with", "can", "please"}


def _echoes(user: str, say: str) -> bool:
    """Parroting the user back: very similar AND adding nothing of its own."""
    return SequenceMatcher(None, user.lower(), say.lower()).ratio() > 0.7 and not (_content(say) - _content(user))


def _parrots(user: str, say: str, allowed: str = "") -> bool:
    """Saying the user's own words back instead of answering: a short opening made of their
    words, or any three-word run copied from them. Greetings back are fine, and so is restating
    a result or a move ("Half a metre.")."""
    u, s = _words(user), _words(say)
    if not u or not s:
        return False
    free = set(_words(allowed)) | _MEASURE_WORDS | {w for w in u if w.replace(".", "").isdigit() or w in _NUMBER_WORDS}
    first = _words(_SENTENCE.split(say.strip())[0])
    if 1 <= len(first) <= 4 and not set(first) <= _GREETING | free:
        mine = sum(w in set(u) and w not in free for w in first)
        if mine >= 2 and mine / len(first) >= 2 / 3:
            return True
    trigrams = {tuple(u[i:i + 3]) for i in range(len(u) - 2)}
    plain = free | _PLAIN_WORDS
    return any(tuple(s[i:i + 3]) in trigrams and not set(s[i:i + 3]) <= plain for i in range(len(s) - 2))


#: Words a report may add around the facts without becoming chatter.
_REPORT_WORDS = {"i", "i'm", "i've", "it's", "that's", "done", "now", "and", "then", "the", "a", "an", "to", "of",
                 "at", "is", "was", "in", "on", "just", "okay", "ok", "you", "your", "it", "there", "have", "has"}


def _reports(sentence: str, facts: str) -> bool:
    """A sentence made only of this turn's own facts: "Turned left 90 degrees." after the
    wheels turned left 90 degrees. Saying what just happened is never a repeat, even when the
    same thing happened a moment ago ("Again.")."""
    words, known = _words(tools.digits(sentence)), set(_words(tools.digits(facts))) | _REPORT_WORDS
    return bool(facts) and bool(words) and all(w in known for w in words)


def _is_question(text: str) -> bool:
    return text.rstrip().endswith("?") or bool(re.match(
        r"\W*(who|what|where|when|why|which|how|did|do|does|are|is|was|were|have|has|can|could|will|would)\b",
        text, re.I))


def _repeats(say: str, recent: list[str], facts: str = "", loose: bool = True) -> bool:
    """Saying something he already said in the last few turns: a whole sentence again, or
    (`loose`) a line that is mostly the same words. Sentences that only report this turn's
    facts (`facts`: what the wheels did and what the tools returned) don't count. The loose
    test is not for answers to questions: "What are you doing?" after "I'm following you" has
    one true answer, and it is bound to sound like the line before."""
    kept = [x for x in _SENTENCE.split(say) if not _reports(x, facts)]
    if not kept:
        return False
    mine = [" ".join(_words(x)) for x in kept if len(_words(x)) >= 3]
    rest = " ".join(kept).lower()
    whole = " ".join(_words(rest))
    for line in recent:
        if whole == " ".join(_words(line)):                       # the very same line, however short
            return True
        if loose and SequenceMatcher(None, rest, line.lower()).ratio() > 0.6:
            return True
        theirs = {" ".join(_words(x)) for x in _SENTENCE.split(line) if len(_words(x)) >= 3}
        if any(m in theirs for m in mine):
            return True
    return False


def _asked_before(user: str, earlier: str) -> bool:
    """The same question again ("What's your name?" … "I asked, what's your name?"): the same
    answer is then the right one."""
    a, b = " ".join(_words(user)), " ".join(_words(earlier))
    return bool(a and b) and (SequenceMatcher(None, a, b).ratio() > 0.8 or (len(_words(earlier)) >= 3 and b in a))


def unaddress(say: str) -> str:
    """Take "Noir" out where the line calls the USER Noir: "Good morning, Noir." → "Good morning."."""
    say = re.sub(r",\s*noir\b(?=\s*[.!?,]|$)", "", say, flags=re.I)
    say = re.sub(r"^((?:hey|hi|hello|good \w+|thanks|congrats\w*|well|okay|ok|sorry))[ ,]+noir\b,?", r"\1,", say,
                 flags=re.I)
    say = re.sub(r"^noir\s*,\s*", "", say, flags=re.I)
    say = re.sub(r",\s*([.!?])", r"\1", say).strip()
    return say[:1].upper() + say[1:]


# ── Numbers: everything in a line that measures something must be backed up ──

_UNITS = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8,
          "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15,
          "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19, "twenty": 20, "thirty": 30, "forty": 40,
          "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90}
_SCALES = {"hundred": 100, "thousand": 1000, "million": 1_000_000}


def spoken_numbers(text: str) -> set[int]:
    """Every number written out in words: "eighty-two" → 82, "six thousand nine hundred twelve"
    → 6912, "three hundred and ninety-one" → 391."""
    out = set()
    for clause in re.split(r"[,.;:!?]", text.lower()):
        total, current, inside, after_scale = 0, 0, False, False
        for w in re.findall(r"[a-z]+", clause.replace("-", " ")) + ["|"]:
            if w in _UNITS:
                current += _UNITS[w]
                inside, after_scale = True, False
            elif w in _SCALES and inside:
                if _SCALES[w] == 100:
                    current *= 100
                else:
                    total += current * _SCALES[w]
                    current = 0
                after_scale = True
            elif w == "and" and inside and after_scale:
                continue
            elif inside:
                out.add(total + current)
                total, current, inside, after_scale = 0, 0, False, False
    return out


_NUMWORD = (r"(?:zero|one|two|three|four|five|six|seven|eight|nine|ten|eleven|twelve|thirteen|fourteen|fifteen|"
            r"sixteen|seventeen|eighteen|nineteen|twenty|thirty|forty|fifty|sixty|seventy|eighty|ninety|hundred|thousand)")
_NUM = r"\d[\d,]*(?:\.\d+)?"
#: A number with a unit: distances, angles, times, percentages.
_MEASURE = re.compile(rf"(?<![\d.])({_NUM})\s*(degrees?|°|cm|centimet\w+|millimet\w+|mm|metres?|meters?|m\b|feet|foot|ft|"
                      r"minutes?|mins?|seconds?|secs?|hours?|percent|%)", re.I)
#: A count of things: "three chairs", "2 people". Only from two up: "one" is mostly idiom.
_COUNT = re.compile(rf"(?<![\d.])({_NUM})\s+(?:[a-z]+\s+)?(people|persons|men|women|kids|children|[a-z]{{3,}}s)\b", re.I)
_DECIMAL = re.compile(r"(?<![\d.])\d+\.\d+(?![\d.])")


def _nums(text: str) -> list[float]:
    """Every number in a text, number words included ("forty-five" → 45, "half a metre" → 0.5)."""
    t = tools.digits(text)
    return [float(n.replace(",", "")) for n in re.findall(_NUM, t)] + said_distances(text)


def _close(a: float, b: float) -> bool:
    return abs(a - b) <= max(0.011, 0.02 * abs(b))


def _backed(value: float, have: list[float], scales=(1,)) -> bool:
    return any(_close(value * s, h) for h in have for s in scales)


_SPELLED_DURATION = re.compile(r"(\d+(?:\.\d+)?)\s*(hours?|minutes?|mins?|seconds?|secs?)\b", re.I)


def _seconds(text: str) -> float:
    """"1 minute 30 seconds" → 90. Only spelled-out units: "0.5 m" is a distance, not minutes."""
    return sum(float(n) * {"h": 3600, "m": 60, "s": 1}[u[0].lower()]
               for n, u in _SPELLED_DURATION.findall(tools.digits(text)))


_DISTANCE_UNIT = re.compile(r"^(cm|centimet|millimet|mm|met|m$|feet|foot|ft)", re.I)
_TIME_UNIT = re.compile(r"^(minute|min|second|sec|hour)", re.I)


def ungrounded_numbers(say: str, sources: str) -> set[str]:
    """Measurements, counts and decimals in the line ("0.8 m", "fifty-five degrees", "three
    chairs") that match nothing the user said, the wheels did, a tool returned, the scene or
    memory holds. Distances are compared in metres, so "50 cm" matches "0.5 m", and a duration
    may be restated in other units ("90 seconds" for "1 minute 30 seconds")."""
    have = _nums(sources)
    have += [d for d in (_seconds(part) for part in re.split(r"[;,.]\s", sources)) if d]
    line = tools.digits(say)
    stray = set()
    for m in _MEASURE.finditer(line):
        v, unit = float(m.group(1).replace(",", "")), m.group(2)
        if _DISTANCE_UNIT.match(unit):
            continue                                   # compared in metres below
        scales = (1, 60, 1 / 60) if _TIME_UNIT.match(unit) else (1,)
        if not _backed(v, have, scales):
            stray.add(m.group(0).strip())
    for v in said_distances(say):
        if not _backed(v, have):
            stray.add(f"{tools.number(v)} m")
    for m in _COUNT.finditer(line):
        v = float(m.group(1).replace(",", ""))
        if v >= 2 and not _DISTANCE_UNIT.match(m.group(2)) and not _backed(v, have):
            stray.add(m.group(0).strip())
    for m in _DECIMAL.finditer(line):
        if _MEASURE.match(line, m.start()):
            continue                                   # a measurement, checked above
        if not _backed(float(m.group(0)), have):
            stray.add(m.group(0))
    return stray


def clock_ok(say: str, sources: str) -> bool:
    """A time of day in his line has to be the real one or one a result gave, give or take a minute."""
    known = [(int(h) % 12, int(mi)) for h, mi in re.findall(r"\b(\d{1,2}):(\d{2})\b", sources)]
    for m in _CLOCK.finditer(say):
        hour = int(m.group(1) or m.group(3) or m.group(5)) % 12
        minutes = m.group(2) or m.group(4)
        minute = int(minutes) if minutes else None
        if not any(hour == h and (minute is None or abs(minute - mi) <= 1) for h, mi in known):
            return False
    return True


# ── Names: only people he knows or the user named ───────────────────────────

_NOT_NAMES = {"i", "it", "that", "this", "there", "here", "he", "she", "they", "we", "you", "nothing", "something",
              "someone", "somebody", "nobody", "no", "yes", "noir", "everything", "everyone", "which", "what", "who",
              "where", "when", "why", "how", "the", "a", "an", "my", "your", "his", "her", "their", "our", "one",
              "today", "tomorrow", "yesterday", "monday", "tuesday", "wednesday", "thursday", "friday", "saturday",
              "sunday", "january", "february", "march", "april", "may", "june", "july", "august", "september",
              "october", "november", "december", "stop", "done", "okay", "ok", "fine", "sure", "right", "left",
              "battery", "timer", "half", "all", "not", "just", "still", "now", "then", "also", "good", "well",
              "sorry", "thanks", "hello", "hi", "hey", "morning", "evening", "afternoon", "night", "home", "dock",
              "nice", "welcome", "back", "anyone", "anybody", "none", "eighty", "three", "two", "four", "five"}
_PRONOUNS = {"me", "you", "him", "her", "them", "us", "myself"}
_NAME = r"([A-Z][a-z]{1,15})"
_PERSON_CONTEXTS = [
    re.compile(r"(?i:\b(?:i see|i saw|i spotted|i can see|seen|saw|met|meet|hello|hi|hey|morning|evening|afternoon|"
               r"night|bye|goodbye|thanks|welcome|sorry|that's|that is|this is|it's|with|and|named|called|"
               r"following|follow|found|recognise|recognize|remember|knows?|for))\s+" + _NAME + r"\b"),
    re.compile(r"\b" + _NAME + r"(?:'s|\s+(?i:is|was|has|came|left|walked|just|stopped|stood|sat|went|arrived|"
               r"might|may|looks|seems))\b"),
    re.compile(r",\s*" + _NAME + r"\s*[.!?]*\s*$"),
    re.compile(r"^" + _NAME + r",\s"),
]


def ungrounded_names(say: str, sources: str, known: list[str]) -> set[str]:
    """People's names in the line that are neither known to him nor in the user's words, a
    result, the scene or memory. Only capitalised words in a person's place are looked at:
    "I saw Alice", "Bob is here", "Thanks, Alice."."""
    allowed = {w.lower() for w in re.findall(r"[A-Za-z]+", sources)} | {n.lower() for n in known}
    found = set()
    for pattern in _PERSON_CONTEXTS:
        for m in pattern.finditer(say):
            name = m.group(1)
            if name.lower() not in _NOT_NAMES and name.lower() not in allowed:
                found.add(name)
    return found


# ── Results that must be stated ─────────────────────────────────────────────

_FAILED = r"can't|couldn't|cannot|could not|unable|not able|didn't|did not|won't|no one|nobody|isn't|not"
#: (pattern on a result part, the group that must be said, a regex any of whose words will do)
_REQUIRED: list[tuple[re.Pattern, int | None, str | None]] = [
    (re.compile(r"^I'm here listening"), None, r"listen|ready|wait|idle|standby|standing by|on hand"),
    (re.compile(r"^I'm charging on the dock"), None, r"charg|dock"),
    (re.compile(r"^I'm moving right now"), None, r"mov|driv|roll"),
    (re.compile(r"^I'm currently following"), None, r"follow|trail|alongside"),
    (re.compile(r"^I'm currently patrolling"), None, r"patrol|rounds|route"),
    (re.compile(r"^I'm currently heading home"), None, r"dock|head.{0,12}home|going home"),
    (re.compile(r"^I'm currently looking around"), None, r"look|scan|survey"),
    (re.compile(r"^I'm currently keeping watch"), None, r"watch|guard|sentry"),
    (re.compile(r"^I'm currently doing a detective"), None, r"detective|investigat"),
    (re.compile(r"^I'm currently playing hide"), None, r"hide|seek|game"),
    (re.compile(r"^I haven't recorded"), None, r"no |not |haven't|nothing|haven.t|yet"),
    (re.compile(r"^(?:drove forward|backed up|slid (?:left|right)|turned (?:left|right)) ([\d.]+)"), 1, None),
    (re.compile(r"^(?:turned|slid) (left|right)"), 1, None),
    (re.compile(r"of [\d.]+ (?:m|degrees) and stopped: something is in the way"), None,
     r"in the way|block|obstacle|something (is )?(ahead|in front|there)|too close|stopped"),
    (re.compile(r"of [\d.]+ (?:m|degrees) and stopped because Stop"), None, r"stop"),
    (re.compile(r"and stopped: you took the wheel"), None, r"you took|took (the wheel|over)|you('re| are) driving|"
                                                          r"you have the wheel|your hands|you drove|took control"),
    (re.compile(r"and stopped: the move was cancelled"), None, r"cancel|stopped"),
    (re.compile(r"^(?:drove|backed up|slid|turned)(?: (?:forward|left|right))? ([\d.]+) of"), 1, None),
    (re.compile(r"^didn't .*: something is in the way"), None, r"in the way|block|obstacle|something (is )?(ahead|in front|"
                                                              r"there)|too close|can't|couldn't|didn't"),
    (re.compile(r"^didn't .*: Stop is on"), None, r"stop"),
    (re.compile(r"^didn't .*: you said no"), None, r"you said no|declin|didn't (want|let|allow)|not allowed|no go|"
                                                   r"stay(ed)? (put|where)|didn't move|won't|said no|your call|refus"),
    (re.compile(r"^didn't .*: I'm not allowed"), None, r"not allowed|can't|cannot|isn't allowed|no permission|"
                                                       r"not permitted|off|switched|setting"),
    (re.compile(r"^tried to .* failed"), None, r"fail|couldn't|could not|didn't|problem|went wrong|stuck"),
    (re.compile(r"^last saw "), None, "__sighting__"),
    (re.compile(r"^haven't seen"), None, r"haven't seen|have not seen|never seen|not seen|no sign|didn't see|"
                                         r"no record|haven't spotted|no trace|not in my|nothing on"),
    (re.compile(r"^no picture"), None, r"can't see|cannot see|no picture|camera|blind|nothing to see|no image|"
                                       r"no view|dark"),
    (re.compile(r"^nobody in view"), None, r"nobody|no one|no-one|alone|empty|don't see anyone|can't see anyone|"
                                           r"just (me|you)|only (me|you)|no people|nobody's"),
    (re.compile(r"^in view: (.+)$"), None, "__names__"),
    (re.compile(r"^in view: (?:someone|\w+ (?:person|people)) I don't"), None,
     r"\bperson|people|stranger|someone|somebody|unrecognized|unfamiliar|unidentified|figure"),
    (re.compile(r"^I can't tell whether anyone"), None,
     r"can't tell|cannot tell|can't be sure|can't make out|unclear|unsure|not sure|uncertain|hard to tell"),
    (re.compile(r"^stored (\w+)'s face"), 1, None),
    (re.compile(r"^couldn't "), None, _FAILED),
    (re.compile(r"^can't "), None, _FAILED),
    (re.compile(r"^no range reading"), None, r"no reading|can't tell|cannot tell|don't know|unknown|no range|"
                                             r"can't measure|not sure|no idea|sensor"),
    (re.compile(r"nearest thing ahead is ([\d.]+) m"), 1, None),
    (re.compile(r"^driven ([\d.]+) m"), 1, None),
    (re.compile(r"the time is (\d{1,2}):\d{2}"), 1, None),
    (re.compile(r"today is (\w+day)"), 1, None),
    (re.compile(r"battery is at (\d+)%"), 1, None),
    (re.compile(r"^no battery reading"), None, r"don't know|no reading|can't (tell|read)|unknown|not sure"),
    (re.compile(r"= (-?[\d,]+(?:\.\d+)?)$"), 1, None),
    (re.compile(r"landed on (heads|tails)"), 1, None),
    (re.compile(r"rolled a (\d+)"), 1, None),
    (re.compile(r"picked (\d+)"), 1, None),
    (re.compile(r"timer set[^:]*: (\d+)"), 1, None),
    (re.compile(r"^(?:[\w ]+): (\d+) \w+ left"), 1, None),
    (re.compile(r"(no timers running)"), 1, None),
]


def missing_results(say: str, results: str) -> list[str]:
    """The bits of the results the line leaves out: a number, heads or tails, "haven't seen",
    "something is in the way". Each result is checked on its own, against every rule it fits
    (a move that stopped short needs both how far it got and why it stopped)."""
    missing = []
    for part in [p for p in results.split("; ") if p]:
        for pattern, group, words in _REQUIRED:
            m = pattern.search(part)
            if not m:
                continue
            if words == "__names__":
                names = [n.strip() for n in re.split(r",| and ", m.group(1)) if n.strip()]
                missing += [n for n in names if n[:1].isupper() and n.lower() not in say.lower()]
            elif words == "__sighting__":
                if not _gives_sighting(say, part):
                    missing.append(part.split(" (")[0])
            elif words is not None:
                if not re.search(words, say, re.I):
                    missing.append(part)
            elif group is not None and not _mentions(say, m.group(group)):
                missing.append(m.group(group))
    return list(dict.fromkeys(missing))


_SIGHTING = re.compile(r"^last saw .+? (just now|(?:today|yesterday|on [\w ]+?) at (\d{1,2}):(\d{2}) [ap]m)"
                       r"(?:, place: ([\w ]+?))?(?:,| \(|$)")


def _gives_sighting(say: str, part: str) -> bool:
    """A "last saw …" result is in the line when it gives where or when: the place, the hour,
    or "just now". "I haven't seen her today" after memory found her at 4:16 gives neither."""
    m = _SIGHTING.search(part)
    if not m:
        return True
    text = say.lower()
    if m.group(4) and m.group(4).lower() in text:
        return True
    if m.group(1) == "just now":
        return bool(re.search(r"just now|moment|second|right now|just saw|minute", text))
    return _mentions(say, m.group(2))


def _mentions(say: str, term: str) -> bool:
    text = say.lower().replace(",", "")
    term = term.lower().replace(",", "")
    if re.search(rf"(?<![\d.]){re.escape(term)}(?![\d])", text):
        return True
    try:
        value = float(term)
    except ValueError:
        return term in text
    return any(_close(v, value) or _close(v / 100, value) for v in _nums(say) + [float(n) for n in spoken_numbers(text)])


#: Results that already read as something he did or found: "I" goes in front.
_FIRST_PERSON = re.compile(r"^(drove|backed|slid|turned|didn't|tried|haven't|started|stored|stopped|set|"
                           r"heading|last saw|saw|couldn't|can't|driven|remembered|forgot)\b")


def plain_result(results: str) -> str:
    """When the model won't say the result, say it plainly ourselves."""
    out = []
    for part in results.split("; "):
        if part == CANCEL_CLARIFY:
            out.append(part)
        elif m := re.search(r"the time is (\S+ [ap]m)", part):
            out.append(f"It's {m.group(1)}.")
        elif m := re.search(r"today is (.+)", part):
            out.append(f"It's {m.group(1)}.")
        elif m := re.search(r"battery is at (\d+)%(.*)", part):
            out.append(f"Battery's at {m.group(1)} percent{m.group(2)}.")
        elif m := re.search(r"= (-?[\d,]+(?:\.\d+)?)$", part):
            out.append(f"That's {m.group(1)}.")
        elif m := re.search(r"landed on (heads|tails)", part):
            out.append(f"It's {m.group(1)}.")
        elif m := re.search(r"rolled a (\d+)", part):
            out.append(f"You rolled a {m.group(1)}.")
        elif m := re.search(r"picked (\d+)", part):
            out.append(f"{m.group(1)}.")
        elif m := re.search(r"timer set(?: for ([^:]+))?: (.+)", part):
            out.append(f"Timer set{' for ' + m.group(1) if m.group(1) else ''}: {m.group(2)}.")
        elif m := re.search(r"^in view: (.+)", part):
            out.append(f"I can see {m.group(1)}.")
        elif part.startswith("nobody in view"):
            out.append("I don't see anyone.")
        elif part.startswith("no picture"):
            out.append("I can't see anything right now: the camera isn't sending pictures.")
        elif _FIRST_PERSON.match(part):
            out.append("I " + part.rstrip(".") + ".")
        else:
            out.append(part[:1].upper() + part[1:].rstrip(".") + ".")
    return " ".join(out)


# ── The checks on a line ────────────────────────────────────────────────────

@dataclass
class Facts:
    """Everything a line may draw on, for the checks."""

    user: str
    context: str = ""
    results: str = ""
    did: str = ""
    scene: str = ""
    memory: str = ""
    known: list[str] = field(default_factory=list)
    recent: list[str] = field(default_factory=list)
    #: What the user said before each of `recent`, so the same question may get the same answer.
    asked: list[str] = field(default_factory=list)
    #: What the wheels and tools did in those recent turns: "How far did you just go?" may be answered.
    past: str = ""

    def sources(self) -> str:
        """Everything a number or a name may come from. His own recent lines are in it: each
        was checked when it was said, so "half a metre" a turn later is still backed up."""
        return " ".join((self.user, self.context, self.results, self.did, self.scene, self.memory, self.past,
                         *self.asked, *self.recent))


def checks(say: str, f: Facts) -> list[tuple[str, str | None]]:
    """Every check on a draft, in order of how much it matters: [(name, why it failed or None)]."""
    sources = f.sources()
    sentences = [" ".join(_words(x)) for x in _SENTENCE.split(say) if _words(x)]
    parts = f.results.split("; ") if f.results else []
    moved = bool(f.did) or any(p.startswith(("drove", "backed", "slid", "turned", "I'm now", "tried"))
                               for p in parts)
    looked = bool(f.scene) or any(p.startswith(("in view", "nobody in view")) for p in parts)
    out: list[tuple[str, str | None]] = []

    def check(name: str, failed: bool, why: str) -> None:
        out.append((name, why if failed else None))

    empty = not say.strip()
    check("said something", empty, "said nothing")
    if empty:
        return out
    face_reports = [p for p in parts if p.startswith(("in view:", "nobody in view",
                                                      "I can't tell whether anyone is in this picture"))]
    if face_reports:
        evidence = " ".join(face_reports)
        unmatched = ungrounded_names(say, evidence, [])
        unmatched.update(n for n in f.known if _mentions(say, n) and not _mentions(evidence, n))
        check("names match visible faces", bool(unmatched), "only name people the face recognizer matched in this view")
        if len(parts) == len(face_reports) and not f.did:
            check("no invented person distance", bool(said_distances(say)),
                  "the face observation gave no distance to anyone; report only who is in view")
        check("camera viewpoint", bool(re.search(r"\bin front of you\b", say, re.I)),
              "the picture shows what is in front of you, the rover; use 'in front of me'")
        if any(p.startswith("in view:") for p in face_reports):
            check("reports visible people", bool(re.search(r"\bnobody\b|\bno[- ](?:one|people|person)\b|"
                  r"\b(?:don't|do not|can't|cannot|didn't|did not) (?:see|spot|make out) "
                  r"(?:(?:a|any|another|the) )?(?:anyone|anybody|one|people|person|human)\b|"
                  r"\b(?:isn't|is not|aren't|are not) (?:a |any )?(?:anyone|people|person)\b", say, re.I)),
                  "a person is in view; lack of a name does not mean the room is empty")
    if f.results == CANCEL_CLARIFY:
        check("asks what to cancel", not re.search(r"\b(?:which|what)\b[^.?!]*\?$", say.strip(), re.I)
              or bool(re.search(r"\b(?:cancelled|canceled|stopped|removed|deleted|no record)\b", say, re.I)),
              "ask which timer or activity the user means")
    if report_question(f.user) == "activity":
        check("answers you directly", bool(re.search(r"checking in with|check[- ]in with|"
              r"(?:that|this)(?:'s| is) what happened|they(?:'re| are) asking", say, re.I)),
              "just tell the user what you're doing right now")
    check("not an echo", _echoes(f.user, say), "repeated the user")
    check("own words", _parrots(f.user, say, " ".join((f.results, f.did))),
          "repeated their words back; answer what they MEAN, in your own words")
    earlier = [line for i, line in enumerate(f.recent)
               if not (i < len(f.asked) and _asked_before(f.user, f.asked[i]))]
    check("not repeating himself", bool(earlier) and _repeats(say, earlier, " ".join((f.results, f.did)),
                                                               loose=not _is_question(f.user)),
          "used the same words as a moment ago; answer this in different words")
    check("no swearing", bool(_PROFANE_LINE.search(say)), "swore; you're above that")
    check("no repeats in the line", len(sentences) != len(set(sentences))
          or bool(re.search(r"\b(\w+(?: \w+){0,2})[.,!?]? \1[.,!?]? \1\b", say.lower())),
          "repeated the same words within your line")
    check("possible promises", bool(_IMPOSSIBLE.search(say)),
          "promised something you physically can't do (you're a small rover: no arms, no stairs, one room)")
    check("in character", bool(_SLIP.search(say)), "broke character")
    check("not a caricature", bool(_CARICATURE.search(say)),
          "slipped into a hard-boiled act; be plain and dry, in the first person")
    check("calls you 'you'", bool(_ADDRESSES_AS_NOIR.search(say) and _ADDRESSES_AS_NOIR.search(unaddress(say))),
          "called the user Noir; YOU are Noir, the user is a human you call 'you'")
    check("not an example line", any(_copies(say, f.user, q, line) for q, _, line in SPEAK_SHOTS),
          "copied an example line")
    check("owns what he did", bool(f.did) and bool(_DENIES.search(say)),
          f"denied what your wheels did ({f.did}); you DID it")
    # Asked what he did ("How far did you go?") after really doing it, he may say so.
    recalling = bool(f.past) and bool(_ASKS_ABOUT_PAST.search(f.user) or _ASKS_DEEDS.search(f.user))
    check("no made-up moves", not moved and not recalling and bool(_CLAIMS_MOVE.search(say)),
          "said you moved, but your wheels did nothing this turn")
    check("no made-up sightings", not looked and bool(_CLAIMS_SIGHT.search(say)),
          "described a picture you didn't take; you didn't look this turn")
    check("past sighting backed up", not looked and not any(p.startswith("last saw ") for p in parts)
          and not (recalling and "last saw " in f.past.lower()) and bool(re.search(
              r"\bi (?:just |last )?(?:saw|spotted|noticed)\b|\bi(?:'ve| have) seen\b", say, re.I)),
          "claimed a sighting without a camera or memory result")
    borrowed = sorted(w for w in set(_words(say)) & _EXAMPLE_THINGS if w not in set(_words(sources)))
    check("nothing from the examples", bool(borrowed),
          f"mentioned things from an example, not from this turn ({', '.join(borrowed)})")
    check("real clock", not clock_ok(say, sources), "made up a time; use the real time from the note")
    check("plain text", "{" in say or '"say"' in say, "wrapped JSON inside the line")
    stray = ungrounded_numbers(say, sources)
    truth = f.results or f.did or f.scene
    check("numbers backed up", bool(stray), f"said a number that isn't true ({', '.join(sorted(stray))})"
          + (f"; what actually happened: {truth}" if truth else "; don't make numbers up"))
    names = ungrounded_names(say, sources, f.known)
    check("names backed up", bool(names), f"named someone you don't know ({', '.join(sorted(names))}); "
                                          "only use names the user said or you were told")
    missing = missing_results(say, f.results)
    check("states the result", bool(missing), f"didn't state the result ({'; '.join(missing)})")
    check("no internet", bool(_ASKS_OUTSIDE.search(f.user)) and not f.results and not _ADMITS.search(say),
          "made something up: you have no internet, so say you can't know")
    return out


def _copies(say: str, user: str, example_q: str, example_line: str) -> bool:
    """An example's answer given to a different question. Its wording with this turn's own
    numbers ("I got 0.2 metres in" after the example's 0.3) is a report, not a copy."""
    if SequenceMatcher(None, say.lower(), example_line.lower()).ratio() <= 0.8:
        return False
    if SequenceMatcher(None, user.lower(), example_q.split("\n")[0].lower()).ratio() >= 0.8:
        return False
    theirs = set(_nums(example_line))
    return not theirs or theirs <= set(_nums(say))


def guard(say: str, f: Facts) -> str | None:
    """Why the draft fails, or None if it passes."""
    return next((why for _, why in checks(say, f) if why), None)


def _trim(say: str) -> str:
    say = " ".join(say.split())
    if len(say.split()) <= MAX_WORDS:
        return say
    out = ""
    for sentence in _SENTENCE.split(say):
        if len((out + " " + sentence).split()) > MAX_WORDS:
            break
        out = f"{out} {sentence}".strip()
    return out or " ".join(say.split()[:MAX_WORDS])


def _shot(do, amount=0, text=""):
    return {"do": do, "amount": amount, "text": text}


def _one(do, amount=0, text=""):
    return {"do": do, "text": text}


def clean_action(a: dict) -> dict:
    try:
        amount = abs(float(a.get("amount") or 0))
    except (TypeError, ValueError):
        amount = 0.0
    if amount != amount or amount == float("inf"):   # NaN or infinity from a broken answer
        amount = 0.0
    return {"do": a["do"], "amount": amount, "text": " ".join(str(a.get("text") or "").split())[:120]}


# ── The turn's two halves ───────────────────────────────────────────────────

@dataclass
class Plan:
    wheels: list[dict]
    skills: list[dict]
    tools: list[dict]
    mood: str | None
    steps: list[dict]

    def to_dict(self) -> dict:
        return {"wheels": self.wheels, "skills": self.skills, "tools": self.tools, "mood": self.mood}


@dataclass
class Line:
    mood: str
    say: str
    valid: bool
    steps: list[dict]
    checks: list[dict]
    fallback: bool = False


#: on_step(key, label, status, ms, detail) — status run | done | fail.
OnStep = Callable[..., None]


def _quiet(*_a, **_k) -> None:
    pass


class Agent:
    def __init__(self, brain, persona: str) -> None:
        self.brain = brain
        self.persona = persona
        self._pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="agent")
        #: The last request and what was done, for "again" / "the other way".
        self.last: tuple[str, list[dict]] | None = None
        #: What was said, as text: (user, mood, line). Tool chatter is never replayed.
        self.history: list[tuple[str, str, str]] = []
        #: What the wheels and tools did in each of those turns ("" for talk), for the checks only.
        self.deeds: list[str] = []

    def reset(self) -> None:
        self.history.clear()
        self.deeds.clear()
        self.last = None

    def remember(self, text: str, mood: str, say: str, did: str = "") -> None:
        if say:
            self.history.append((text, mood, say))
            self.deeds.append(did)
            del self.history[:-MAX_HISTORY_TURNS]
            del self.deeds[:-MAX_HISTORY_TURNS]

    def close(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)

    # ── Plan ────────────────────────────────────────────────────────────────

    def plan(self, text: str, on_step: OnStep = _quiet, running: list[str] | None = None,
             cancel_target: dict | None = None) -> Plan:
        """What to do and the mood: wheels, skills, tools and mood, in parallel. `running` is
        the missions under way, so "that's enough" can be understood as stopping them."""
        running = list(running or [])
        directives = " ".join(_directive_clauses(text))
        # A timer can be cancelled while a mission continues.
        mission_request = _TIMER_CANCEL.sub(" ", directives)
        futures = {which: self._pool.submit(self._plan, text, which, on_step, running, directives, mission_request)
                   for which in ("wheels", "skills", "tools")}
        mood_f = self._pool.submit(self._mood, text, on_step)
        (wheels, w_step), (skills, s_step), (tool_acts, t_step) = (futures[k].result()
                                                                   for k in ("wheels", "skills", "tools"))
        mood, m_step = mood_f.result()
        skills = self.fix_skills(text, self.stop_asked(mission_request, skills, running) + skills
                                 + self.asked_outright(text, skills))
        wheels = self.fix_wheels(directives, self.refer_back(directives, wheels))
        if _DO_ROUNDS.fullmatch(text.strip()):
            skills = [{"do": "patrol", "amount": 0.0, "text": ""}]
        elif report_question(text):
            wheels, skills, tool_acts = [], [], []
        elif CANCEL_REFERENCE.fullmatch(text.strip()):
            wheels = []
            skills = [cancel_target] if cancel_target and cancel_target["do"] == "stop_mission" else []
            tool_acts = [cancel_target] if cancel_target and cancel_target["do"] == "cancel_timer" else []
        if any(s["do"] == "stop_mission" for s in skills) and not _TIMER_CANCEL.search(directives):
            tool_acts = [a for a in tool_acts if a["do"] != "cancel_timer"]
        if any(s["do"] in _FINDS_ITS_WAY for s in skills):
            wheels = []          # "come and find me", "come with me": the mission does the driving
        self.last = (text, wheels + skills + tool_acts)
        return Plan(wheels, skills, tool_acts, mood, [w_step, s_step, t_step, m_step])

    def _last_wheels(self) -> list[dict]:
        return [a for a in self.last[1] if a["do"] in MOVES] if self.last else []

    def refer_back(self, text: str, steps: list[dict]) -> list[dict]:
        """"Again" and "the other way" are worked out from the last move, not left to the model:
        it got the direction wrong about one time in three. Asking what he did moves nothing."""
        if _ASKS_ABOUT_PAST.search(text):
            return []
        previous = self._last_wheels()
        if not previous:
            return steps
        if _ONLY_AGAIN.match(text):
            return [dict(a) for a in previous]
        if _OTHER_WAY.fullmatch(text.strip()):
            return [{**a, "do": _OPPOSITE[a["do"]]} for a in reversed(previous)]
        return steps

    @staticmethod
    def stop_asked(text: str, skills: list[dict], running: list[str]) -> list[dict]:
        """With a mission running, "stop", "enough" or "never mind" end it whatever the planner
        picked: stopping is the one thing that must not depend on a small model's mood. A pick
        of the very mission that is running is dropped ("stop the patrol" is not "patrol")."""
        if not running or not _ASKS_STOP.search(text):
            return []
        skills[:] = [s for s in skills if s["do"] not in running]
        return [] if any(s["do"] == "stop_mission" for s in skills) else [
            {"do": "stop_mission", "amount": 0.0, "text": ""}]

    _PLANNERS = {"wheels": (WHEELS_PROMPT, WHEELS_SHOTS, WHEELS_SCHEMA, WHEELS, MAX_WHEEL_STEPS),
                 "skills": (SKILLS_PROMPT, SKILLS_SHOTS, SKILLS_SCHEMA, SKILLS, 3),
                 "tools": (TOOLS_PROMPT, TOOLS_SHOTS, TOOLS_SCHEMA, TOOLS, 3)}

    def _plan(self, text: str, which: str, on_step: OnStep, running: list[str], directives: str, mission_request: str
              ) -> tuple[list[dict], dict]:
        prompt, shots, schema, allowed, most = self._PLANNERS[which]
        single = which == "skills"
        messages = [{"role": "system", "content": prompt}]
        for user, acts in shots:
            answer = (_one(*(acts[0] if acts else ("none",))) if single
                      else {"actions": [_shot(*a) for a in acts]})
            messages += [{"role": "user", "content": user}, {"role": "assistant", "content": json.dumps(answer)}]
        shown = self._with_previous(text, allowed)
        if single and running:
            shown = f"(Running now: {', '.join(running)}.) {shown}"
        messages.append({"role": "user", "content": shown})
        key, label = f"plan.{which}", f"Plan {which}"
        on_step(key, label, "run")
        t = time.time()
        raw, res = self.brain.chat(messages, schema, 0.0, 200)
        actions = []
        try:
            data = json.loads(raw)
            for a in ([data] if single else data.get("actions", [])):
                if isinstance(a, dict) and a.get("do") in allowed and a.get("do") != "none":
                    actions.append(clean_action(a))
        except (json.JSONDecodeError, AttributeError, TypeError, ValueError):
            pass
        evidence = text + (" " + self.last[0] if self.last and _REFERS_BACK.search(text) else "")
        def supported(a):
            do = a["do"]
            words = evidence
            if do in ("stop_mission", "stop"):
                words = mission_request
            elif do in WHEELS or do in MISSION_SKILLS or do in (
                    "set_timer", "cancel_timer", "forget", "volume_up", "volume_down", "remember_person"):
                words = directives
                if do in WHEELS and not self._last_wheels():
                    words = _BACK_WORDS.sub(" ", words)
            elif do == "remember":
                # "Don't forget my birthday" is an affirmative memory request.
                words = " ".join(_directive_clauses(re.sub(r"\bdon['’]t forget\b", "remember", text, flags=re.I)))
            return re.search(EVIDENCE[do], words, re.I)

        actions = [a for a in actions if supported(a)][:most]
        ms = round((time.time() - t) * 1000)
        failed = getattr(res, "failed", False)
        detail = ", ".join(_act_words(a) for a in actions) or "nothing"
        on_step(key, label, "fail" if failed else "done", ms, detail)
        return actions, {"key": key, "kind": "plan", "label": label, "detail": detail, "raw": raw, "ms": ms,
                         "tokens": int(getattr(res, "eval_count", 0) or 0), "started": t}

    def _with_previous(self, text: str, allowed) -> str:
        """Show the last request and what it did, so "again" / "the other way" / "that" resolve.
        Only when the user refers back: otherwise it just leaks into unrelated requests."""
        if not self.last or not _REFERS_BACK.search(text):
            return text
        prev_text, prev_actions = self.last
        did = ", ".join(f"{a['do']}" + (f" {a['amount']:g}" if a.get("amount") else "")
                        + (f' "{a["text"]}"' if a.get("text") else "")
                        for a in prev_actions if a["do"] in allowed) or "nothing"
        return f'(Previous request: "{prev_text}" It did: {did}.) {text}'

    @staticmethod
    def fix_wheels(text: str, steps: list[dict]) -> list[dict]:
        """Numbers the user said beat the model's; then defaults and the per-step caps.
        A stop ends the list: nothing after "stop" makes sense."""
        distances, angles = said_distances(text), said_angles(text)
        out = []
        for s in steps:
            s = dict(s)
            if s["do"] == "stop":
                out.append({"do": "stop", "amount": 0.0, "text": ""})
                break
            unit = MOVES[s["do"]][2]
            if unit == "m":
                if distances:
                    s["amount"] = distances.pop(0)
                s["amount"] = min(MAX_STEP_M, s["amount"] or DEFAULT_M)
            else:
                if angles:
                    s["amount"] = angles.pop(0)
                s["amount"] = min(MAX_STEP_DEG, s["amount"] or DEFAULT_DEG)
            s["amount"] = round(s["amount"], 3)
            s["text"] = ""
            out.append(s)
        return out[:MAX_WHEEL_STEPS]

    def asked_outright(self, text: str, skills: list[dict]) -> list[dict]:
        """Two questions the skills planner misses too often for something this plain ("Who's
        here?" came back empty from it more often than not): asked in so many words, they run
        whatever it picked. Like the clock and the battery, they need no judgement."""
        have = {s["do"] for s in skills}
        out = []
        if "who_is_here" not in have and _ASKS_WHO.search(text):
            out.append({"do": "who_is_here", "amount": 0.0, "text": ""})
        m = _ASKS_WHERE.search(text)
        if self.last and any(a["do"] == "recall" for a in self.last[1]):
            next_subject = _NEXT_SUBJECT.fullmatch(text.strip())
            if next_subject:
                # The new noun replaces the last search subject across any number of follow-ups.
                skills[:] = [s for s in skills if s["do"] not in ("look", "recall")]
                return out + [{"do": "recall", "amount": 0.0, "text": next_subject.group(1)}]
        if "recall" not in have and m:
            thing = next(g for g in m.groups() if g)
            out.append({"do": "recall", "amount": 0.0, "text": " ".join(thing.split())})
            skills[:] = [s for s in skills if s["do"] != "look"]     # asked what he HAS seen, not what he sees
        return out

    _NAME_SAID = re.compile(r"\b(?i:this is|meet|i'?m|i am|my name is|name'?s|call me|called|named|remember|follow)"
                            r"\s+([A-Z][a-z]+)\b")

    @classmethod
    def fix_skills(cls, text: str, skills: list[dict]) -> list[dict]:
        """One of each skill. A name for remember_person or follow has to be one the user said."""
        out, seen = [], set()
        said_name = next((m.group(1) for m in cls._NAME_SAID.finditer(text)
                          if m.group(1).lower() not in _NOT_NAMES), "")
        heard = set(_words(text))
        for s in skills:
            if s["do"] in seen:
                continue
            seen.add(s["do"])
            s = dict(s)
            if s["do"] in ("remember_person", "follow"):
                name = s["text"].strip()
                if name.lower() in _NOT_NAMES | _PRONOUNS or name.lower() not in heard:
                    name = said_name
                s["text"] = name
            if s["do"] in ("patrol", "detective"):
                # The route's name, when one was given: the model sometimes hands back the whole
                # request ("Do your rounds."), which is no route's name.
                name = _words(s["text"])
                if len(name) > 3 or SequenceMatcher(None, " ".join(name), " ".join(_words(text))).ratio() > 0.7:
                    s["text"] = ""
            out.append(s)
        return out

    # ── Mood ────────────────────────────────────────────────────────────────

    def _mood(self, text: str, on_step: OnStep) -> tuple[str | None, dict]:
        messages = [{"role": "system", "content": MOOD_PROMPT}]
        for user, mood in MOOD_SHOTS:
            messages += [{"role": "user", "content": user}, {"role": "assistant", "content": json.dumps({"mood": mood})}]
        messages.append({"role": "user", "content": text})
        on_step("plan.mood", "Pick mood", "run")
        t = time.time()
        raw, res = self.brain.chat(messages, MOOD_SCHEMA, 0.0, 20)
        try:
            mood = json.loads(raw).get("mood")
        except (json.JSONDecodeError, AttributeError):
            mood = None
        mood = mood if mood in MOODS else None
        ms = round((time.time() - t) * 1000)
        on_step("plan.mood", "Pick mood", "fail" if getattr(res, "failed", False) else "done", ms, mood or "")
        return mood, {"key": "plan.mood", "kind": "plan", "label": "Pick mood", "detail": mood or "", "raw": raw,
                      "ms": ms, "tokens": int(getattr(res, "eval_count", 0) or 0), "started": t}

    # ── Speak ───────────────────────────────────────────────────────────────

    def speak(self, text: str, *, context: str = "", memory: list[str] | None = None, results: list[str] | None = None,
              did: str = "", scene: str = "", mood: str | None = None, known: list[str] | None = None,
              on_step: OnStep = _quiet) -> Line:
        """The line, written knowing everything that happened this turn."""
        memory, results = memory or [], results or []
        system = persona_core(self.persona) + "\n\n" + SPEAK_RULES
        base = [{"role": "system", "content": system}]
        for user, m, line in SPEAK_SHOTS:
            base += [{"role": "user", "content": user},
                     {"role": "assistant", "content": json.dumps({"mood": m, "say": line})}]
        for user, m, line in self.history:
            base += [{"role": "user", "content": user},
                     {"role": "assistant", "content": json.dumps({"mood": m, "say": line})}]
        recent = [line for _, _, line in self.history[-4:]]
        asked = [user for user, _, _ in self.history[-4:]]
        past = "; ".join(d for d in self.deeds[-4:] if d)

        saved = [p.removeprefix("remembered: ") for p in results if p.startswith("remembered: ")]
        report = "; ".join(p for p in results if not p.startswith("remembered: "))
        low_battery = "battery is LOW" in context and not report
        subject = report_question(text)
        rechecked_missing = (len(results) == 1 and report.startswith("haven't seen ")
                             and self.deeds[-1:] == [report] and not did and not scene)
        report_note = RESULTS_NOTE.format(results=report)
        if rechecked_missing:
            report_note += " You checked again. Explain why you cannot place it: you have no recorded sighting."
        if subject == "activity":
            report_note = f"Your current activity: {report}."
        elif subject in ("last_move", "last_action"):
            report_note = f"The record of the earlier action: {report}. Answer their question about it in the past tense."
        notes = [n for n in (SCENE_NOTE.format(scene=scene) if scene else "",
                             report_note if report else "",
                             DID_NOTE.format(did=did) if did else "",
                             MEMORY_NOTE.format(facts="; ".join(saved)) if saved else "",
                             "Your battery is low: mention it." if low_battery else "") if n]
        msg = {"role": "user", "content": text + (f"\n\n({' '.join(notes)}) {FOLLOW_NOTE}" if notes else "")}
        # What changes every turn sits after the history, as its own system message: the
        # prefix before it (persona, examples, the conversation so far) stays byte-identical.
        now = "\n".join(x for x in (f"RIGHT NOW (mention only if it matters): {context}" if context else "",
                                    "WHAT YOU KNOW ABOUT THE USER: " + "; ".join(memory) if memory else "") if x)
        base += [{"role": "system", "content": now}] if now else []
        facts = Facts(user=text, context=context, results=report, did=did, scene=scene,
                      memory=" ".join(memory + saved), known=list(known or []), recent=recent, asked=asked,
                      past=past)

        steps, all_checks, said_mood, say, valid, model_down = [], [], "neutral", "", False, False
        temperature, nudge = 0.55, None
        for attempt in range(2):
            key = "line" if attempt == 0 else "line.retry"
            label = "Write line" if attempt == 0 else "Rewrite line"
            messages = base + ([{"role": "system", "content": RETRY_NOTE.format(why=nudge)}] if nudge else []) + [msg]
            on_step(key, label, "run")
            t = time.time()
            raw, res = self.brain.chat(messages, SPEAK_SCHEMA, temperature, 120)
            model_down = bool(getattr(res, "failed", False))
            said_mood, say, valid = _read_line(raw)
            if _ADDRESSES_AS_NOIR.search(say):
                say = unaddress(say)            # cheaper and surer than another draft
            ran = checks(say, facts)
            if rechecked_missing:
                repeated = _repeats(say, recent[-1:], loose=False)
                ran.append(("explains the repeat lookup", "Explain that you have no recorded location to go on."
                            if repeated else None))
            all_checks += [{"name": n, "passed": why is None, "note": why or "", "draft": attempt + 1}
                           for n, why in ran]
            nudge = next((why for _, why in ran if why), None)
            ms = round((time.time() - t) * 1000)
            steps.append({"key": key, "kind": "line", "label": label, "detail": say, "raw": raw, "ms": ms,
                          "tokens": int(getattr(res, "eval_count", 0) or 0), "started": t,
                          **({"guard": nudge} if nudge else {})})
            on_step(key, label, "fail" if nudge else "done", ms, nudge or say)
            if nudge is None or model_down:
                break
            temperature = min(1.0, temperature + 0.25)

        fallback = False
        if nudge:
            # Both drafts failed. Fall back to something true, in order of what matters most.
            fallback = True
            if report:
                say = "I checked again. I don't have a recorded location." if rechecked_missing else plain_result(report)
            elif did:
                said_mood, say = "neutral", f"Done. I {did}."
            elif scene:
                said_mood, say = "neutral", plain_scene(scene)
            elif model_down:
                said_mood, say = NO_MODEL
            elif _ASKS_OUTSIDE.search(text):
                said_mood, say = "dry", "No internet down here. You'll have to check that yourself."
            elif len(_words(text)) <= 2:
                said_mood, say = FALLBACK            # too little to go on: asking again is honest
            else:                                    # pure chat: short, dry, not a repeat
                fresh = [line for line in _COMEBACKS if not recent or not _repeats(line, recent)] or _COMEBACKS
                said_mood, say = "dry", fresh[(len(self.history) + len(text)) % len(fresh)]
        # The mood step owns the mood, unless he looked (a picture can change it) or fell back.
        final_mood = said_mood if scene or fallback or not mood else mood
        return Line(final_mood, _trim(say), valid, steps, all_checks, fallback)


def plain_scene(scene: str) -> str:
    """What he saw, said plainly: the answer to the question if there was one, else the caption."""
    m = re.search(r"answer to the question: ([^;]+)", scene)
    text = (m.group(1) if m else scene.split(";")[0]).strip().rstrip(".")
    return (text[:1].upper() + text[1:] + ".") if text else "I looked, but I can't make out much."


def _read_line(raw: str) -> tuple[str, str, bool]:
    """(mood, say, valid). A reply cut short mid-string keeps what was said so far; a whole
    reply nested inside "say" is unwrapped."""
    try:
        data = json.loads(raw)
        mood = data.get("mood") if data.get("mood") in MOODS else "neutral"
        return mood, " ".join(str(data.get("say", "")).split()), True
    except (json.JSONDecodeError, AttributeError):
        say = raw
        for _ in range(3):
            m = _SAY.search(say)
            if not m:
                break
            say = _unescape(m.group(1))
        say = " ".join(say.replace("{", " ").replace("}", " ").split())[:300]
        if say.startswith('"mood"') or not re.search(r"[A-Za-z]", say):
            say = ""
        mood_m = _MOOD.search(raw)
        return (mood_m.group(1) if mood_m and mood_m.group(1) in MOODS else "neutral"), say, False


def _unescape(fragment: str) -> str:
    try:
        return json.loads(f'"{fragment.rstrip(chr(92))}"')
    except json.JSONDecodeError:
        return fragment.replace('\\"', '"')


_SAY = re.compile(r'"say"\s*:\s*"((?:[^"\\]|\\.)*)')
_MOOD = re.compile(r'"mood"\s*:\s*"(\w+)"')


def _act_words(a: dict) -> str:
    if a["do"] in MOVES:
        return tools.describe_step(a["do"], a["amount"])
    return a["do"].replace("_", " ") + (f" {a['text']}" if a.get("text") else "") + \
        (f" {a['amount']:g}" if a.get("amount") else "")
