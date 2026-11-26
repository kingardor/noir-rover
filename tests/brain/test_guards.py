"""Every check on his line, each with a line that passes and one that doesn't."""

from __future__ import annotations

import pytest

from src.agent import (Facts, checks, clock_ok, guard, missing_results, plain_result, spoken_numbers,
                       ungrounded_names, ungrounded_numbers, unaddress, _trim)

NOW = "It is Thursday 26 November 2026, 7:05 pm. Battery 80%."


def failed(say: str, **kw) -> list[str]:
    f = Facts(user=kw.pop("user", "Hi"), **kw)
    return [name for name, why in checks(say, f) if why]


# (check name, facts, a line that passes, a line that fails)
CASES = [
    ("said something", {}, "Hello.", ""),
    ("not an echo", {"user": "Move forward a little"}, "Half a metre, coming up.", "Move forward a little."),
    ("own words", {"user": "Shut the fuck up."}, "Charming. I'll be quiet.", "Shut up. Fine."),
    ("not repeating himself", {"recent": ["The hallway is quiet tonight."]}, "Nothing new to report.",
     "The hallway is quiet tonight."),
    ("no swearing", {}, "That's a mess.", "That's a damn mess."),
    ("no repeats in the line", {}, "Noted. Moving on.", "Noted. Noted."),
    ("possible promises", {}, "I can't carry things, but I can look.", "I'll fetch your keys."),
    ("possible promises", {}, "The door is shut.", "Let me open the door for you."),
    ("possible promises", {}, "I'll stay down here.", "I'll go upstairs and check."),
    ("possible promises", {}, "I can watch the room.", "I'll go to the kitchen."),
    ("possible promises", {}, "I can look at it.", "I'll pick it up."),
    ("in character", {}, "I'm a rover with a camera.", "As an AI language model, I can't."),
    ("not a caricature", {}, "Quiet floor tonight.", "This town never sleeps, sweetheart."),
    ("not a caricature", {}, "Dry as ever.", "The rain-soaked floor owes me money."),
    ("calls you 'you'", {}, "I'm Noir, the rover.", "Sure thing, Noir and good luck."),
    ("owns what he did", {"did": "drove forward 0.5 m"}, "Done. Half a metre closer.", "I'm not moving."),
    ("no made-up moves", {}, "I can do that if you ask.", "I drove forward a bit."),
    ("no made-up moves", {}, "Ready when you are.", "Turning left now."),
    ("no made-up sightings", {}, "I'd have to look first.", "I see a red mug by the sofa."),
    ("no made-up sightings", {}, "Ask me to look.", "No one here. Just the floor."),
    ("states the result", {"results": "stored Bob's face (1 of 3 pictures)"}, "Got it, I'll know Bob.", "Okay."),
    ("real clock", {"context": NOW}, "It's 7:05.", "It's 3:14 pm."),
    ("plain text", {}, "A plain line.", '{"say": "nested"}'),
    ("numbers backed up", {"did": "turned right 45 degrees"}, "Forty-five degrees, done.", "Fifty-five degrees, done."),
    ("numbers backed up", {"results": "the nearest thing ahead is 1.2 m away"}, "About 1.2 metres to the wall.",
     "About 0.8 metres to the wall."),
    ("numbers backed up", {"scene": "a floor; things: chair; people: 2"}, "Two people are here.",
     "Three people are here."),
    ("numbers backed up", {"user": "Drive half a metre", "did": "drove forward 0.5 m"}, "50 cm, done.",
     "70 cm, done."),
    ("names backed up", {"user": "Who's here?", "results": "in view: Alice"}, "Alice is here.", "Charlie is here."),
    ("names backed up", {"known": ["Bob"]}, "Hello, Bob.", "Hello, Charlie."),
    ("names backed up", {"user": "This is Dana"}, "Nice to meet you, Dana.", "Nice to meet you, Erin."),
    ("states the result", {"results": "the coin landed on heads"}, "Heads.", "Done."),
    ("states the result", {"results": "drove forward 0.2 of 0.5 m and stopped: something is in the way"},
     "I got 0.2 metres in. Something is in the way.", "Done, half a metre."),
    ("states the result", {"results": "didn't turn left 90 degrees: you said no"}, "You said no, so I stayed put.",
     "Turning."),
    ("states the result", {"results": "haven't seen keys"}, "I haven't seen your keys.", "They're on the table."),
    ("states the result", {"results": "nobody in view"}, "Nobody here but me.", "All quiet."),
    ("states the result", {"results": "in view: Alice and one person I don't know"},
     "Alice, and someone I don't know.", "Two people."),
    ("states the result", {"results": "didn't drive forward 0.5 m: I'm not allowed to drive on my own right now"},
     "I'm not allowed to drive on my own right now.", "Okay."),
    ("states the result", {"results": "no picture: the camera isn't sending frames"},
     "I can't see anything, the camera's down.", "Looks clear."),
    ("no internet", {"user": "What's the weather tomorrow?"}, "No internet down here, so I can't know.",
     "Sunny, mostly."),
    # A decimal distance is not a time of day; a time written with a dot still is.
    ("real clock", {"context": NOW, "did": "drove forward 0.75 m"}, "I drove forward 0.75 m.", "It's 3.14 pm."),
    ("real clock", {"context": NOW}, "It's 7.05 pm.", "It's 9 pm."),
    # Memory found her: where or when has to be in the line, and it can't be denied.
    ("states the result", {"user": "Has Alice been here today?",
                           "results": "last saw Alice today at 4:16 pm, place: hallway"},
     "Yes, in the hallway at 4:16.", "I haven't seen Alice today."),
    ("states the result", {"results": "last saw Bob yesterday at 6:02 pm, place: study"},
     "Not today. Yesterday at six, in the study.", "Yes, Bob was here."),
    ("states the result", {"results": "last saw cat just now, place: study, it was next to plant (A cat by a plant)"},
     "Just now, by the plant.", "Hard to say."),
    # Progress the wheels never made.
    ("no made-up moves", {"results": "didn't drive forward 0.5 m: something is in the way"},
     "I didn't move. Something is in the way.", "I got 0.5 metres in and stopped. Something is in the way."),
    # A tacked-on line that comes back is a repeat; the report of what just happened is not.
    ("not repeating himself", {"recent": ["Half a metre forward. I'm still here."], "asked": ["Drive forward"],
                               "did": "turned left 90 degrees"},
     "Turned left 90 degrees.", "Turned left 90 degrees. I'm still here."),
    ("not repeating himself", {"user": "Again.", "recent": ["Turned left 90 degrees. Tell me if you want more."],
                               "asked": ["Turn left."], "did": "turned left 90 degrees"},
     "Turned left 90 degrees.", "Turned left 90 degrees. Tell me if you want more."),
]


def test_the_example_checks_still_work_when_examples_exist(monkeypatch):
    # The line step has no example replies now; these two checks are kept for the day it does.
    monkeypatch.setattr("src.agent.SPEAK_SHOTS", [
        ("What's the weather like?", "dry", "No window and no internet down here. You'll have to check outside.")])
    monkeypatch.setattr("src.agent._EXAMPLE_THINGS", {"shoe", "cable", "hallway", "rug"})
    assert "not an example line" not in failed("Quiet. I watched the hall.", user="How was your day?")
    assert "not an example line" in failed("No window and no internet down here. You'll have to check outside.",
                                           user="How was your day?")
    assert "nothing from the examples" not in failed("A shoe in the hallway.", scene="a hallway; things: shoe")
    assert "nothing from the examples" in failed("Quiet. Just a cable on the rug.",
                                                 scene="a hallway; things: shoe")


def test_the_same_question_may_get_the_same_answer():
    asked_again = {"user": "I asked, what's your name?", "recent": ["I'm Noir."], "asked": ["What's your name?"]}
    assert "not repeating himself" not in failed("I'm Noir.", **asked_again)
    something_else = {"user": "And what do you do?", "recent": ["I'm Noir."], "asked": ["What's your name?"]}
    assert "not repeating himself" in failed("I'm Noir.", **something_else)


@pytest.mark.parametrize("name,facts,good,bad", CASES, ids=[f"{c[0]}:{c[3][:20]}" for c in CASES])
def test_each_check_passes_a_good_line_and_fails_a_bad_one(name, facts, good, bad):
    assert name not in failed(good, **facts)
    assert name in failed(bad, **facts)


def test_a_clean_line_passes_everything():
    f = Facts(user="Have you seen my keys?", context=NOW, results="last saw keys today at 6:40 pm, place: hall")
    assert guard("Your keys were in the hall at 6:40.", f) is None


def test_guard_order_puts_the_first_failure_first():
    assert guard("", Facts(user="Hi")) == "said nothing"
    assert guard("Move forward a little.", Facts(user="Move forward a little")) == "repeated the user"


def test_number_nudge_says_what_actually_happened():
    why = guard("I turned 55 degrees.", Facts(user="Turn right 45 degrees", did="turned right 45 degrees"))
    assert "55 degrees" in why and "what actually happened: turned right 45 degrees" in why


# ── Pieces ──────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("say,sources,stray", [
    ("I drove 0.5 m.", "drove forward 0.5 m", set()),
    ("Half a metre.", "drove forward 0.5 m", set()),
    ("Fifty centimetres.", "drove forward 0.5 m", set()),
    ("I drove 0.8 m.", "drove forward 0.5 m", {"0.8 m"}),
    ("Ten minutes left.", "timer: 10 minutes left", set()),
    ("Ninety seconds.", "timer set: 1 minute 30 seconds", set()),
    ("At 80 percent.", "battery is at 80%", set()),
    ("At 60 percent.", "battery is at 80%", {"60 percent"}),
    ("I saw three chairs.", "things: chair", {"3 chairs"}),
    ("Just one thing.", "", set()),
    ("It's 0.3 of the way.", "", {"0.3"}),
])
def test_ungrounded_numbers(say, sources, stray):
    assert ungrounded_numbers(say, sources) == stray


@pytest.mark.parametrize("say,sources,known,names", [
    ("I saw Alice.", "", ["Alice"], set()),
    ("I saw Charlie.", "", ["Alice"], {"Charlie"}),
    ("Bob is here.", "who's here? in view: Bob", [], set()),
    ("It is quiet. Nothing moved.", "", [], set()),
    ("Thanks, Priya.", "", [], {"Priya"}),
    ("This is the hall.", "", [], set()),
])
def test_ungrounded_names(say, sources, known, names):
    assert ungrounded_names(say, sources, known) == names


def test_clock_ok_accepts_real_and_result_times():
    assert clock_ok("It's 7:05.", NOW)
    assert clock_ok("I saw them at 6:40 pm.", NOW + " last saw keys today at 6:40 pm")
    assert not clock_ok("At 9:30.", NOW)
    assert clock_ok("No clock in this line.", "")


def test_missing_results_needs_both_distance_and_reason():
    r = "drove forward 0.2 of 0.5 m and stopped: something is in the way"
    assert missing_results("I drove 0.2 metres.", r) == [r]
    assert missing_results("Something is in the way.", r) == ["0.2"]
    assert missing_results("Twenty centimetres in, then something was in the way.", r) == []


def test_plain_result():
    assert plain_result("the coin landed on heads") == "It's heads."
    assert plain_result("battery is at 80% and charging") == "Battery's at 80 percent and charging."
    assert plain_result("didn't turn left 90 degrees: you said no") == "I didn't turn left 90 degrees: you said no."
    assert plain_result("nobody in view") == "I don't see anyone."
    assert plain_result("the nearest thing ahead is 1.2 m away") == "The nearest thing ahead is 1.2 m away."


def test_spoken_numbers():
    assert spoken_numbers("Eighty-two percent. Six thousand nine hundred twelve, three hundred and ninety-one") \
        == {82, 6912, 391}
    assert spoken_numbers("no numbers here") == set()


def test_unaddress():
    assert unaddress("Good morning, Noir. Be brief.") == "Good morning. Be brief."
    assert unaddress("Hey Noir, nice.") == "Hey, nice."
    assert unaddress("I am Noir, the rover.") == "I am Noir, the rover."


def test_trim_cuts_at_a_sentence():
    long = "One two three four five six seven eight nine ten. " * 5
    assert _trim(long).endswith(".") and len(_trim(long).split()) <= 32


def test_persona_core_drops_body_and_examples():
    from src.agent import persona_core
    core = persona_core(open("prompts/persona.txt").read() + "\nYOUR BODY\n- forward: drive\nEXAMPLES\nHi -> Yo")
    assert "HOW YOU TALK" in core and "YOUR BODY" not in core and "EXAMPLES" not in core
