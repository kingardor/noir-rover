"""The harness with a scripted model: three planners and the mood in parallel, then one line
that knows what happened; numbers the user said; tool evidence; retries; fallbacks."""

from __future__ import annotations

import time

import pytest

from src.agent import MAX_WORDS, NO_MODEL, SPEAK_SHOTS, Agent, _COMEBACKS
from src.brain import Brain
from tests.brain.fakes import act, fake_response


@pytest.fixture
def agent(scripted):
    brain = Brain(client=object())
    brain.chat = scripted
    return Agent(brain, open("prompts/persona.txt").read())


# ── Plan ────────────────────────────────────────────────────────────────────

def test_plan_runs_three_planners_and_mood(agent, scripted):
    scripted.plan = [[act("forward", 0.5), act("look", 0, "what is there"), act("set_timer", 60, "tea")]]
    scripted.mood = ["curious"]
    p = agent.plan("Drive forward, look, and set a one minute tea timer")
    assert sorted(c.get("which", c["kind"]) for c in scripted.calls) == ["mood", "skills", "tools", "wheels"]
    assert [a["do"] for a in p.wheels] == ["forward"] and [a["do"] for a in p.skills] == ["look"]
    assert [a["do"] for a in p.tools] == ["set_timer"] and p.mood == "curious"
    assert [s["key"] for s in p.steps] == ["plan.wheels", "plan.skills", "plan.tools", "plan.mood"]


def test_plan_calls_run_in_parallel(agent, scripted):
    real = scripted.__call__

    def slow(*a):
        time.sleep(0.2)
        return real(*a)

    agent.brain.chat = slow
    started = time.time()
    agent.plan("Hi")
    assert time.time() - started < 0.5


def test_planners_are_cold(agent, scripted):
    agent.plan("Turn left")
    assert all(c["temperature"] == 0.0 for c in scripted.calls)


def test_planner_system_prompts_never_change(agent, scripted):
    agent.plan("Turn left")
    agent.plan("What time is it?")
    firsts = {}
    for c in scripted.calls:
        firsts.setdefault(c.get("which", c["kind"]), set()).add(c["messages"][0]["content"])
    assert all(len(v) == 1 for v in firsts.values())


def test_none_and_unknown_actions_dropped_and_capped(agent, scripted):
    scripted.plan = [[act("none"), act("fly"), act("forward", 0.2), act("back", 0.2), act("turn_left", 9),
                      act("slide_left", 0.1), act("turn_right", 9)]]
    p = agent.plan("forward, back, turn left, slide left and turn right")
    assert [a["do"] for a in p.wheels] == ["forward", "back", "turn_left", "slide_left"]


def test_on_step_reports_each_planner(agent, scripted):
    seen = []
    agent.plan("Hi", on_step=lambda key, label, status, ms=None, detail="": seen.append((key, status)))
    for key in ("plan.wheels", "plan.skills", "plan.tools", "plan.mood"):
        assert (key, "run") in seen and (key, "done") in seen


# ── Numbers the user said beat the model's ──────────────────────────────────

@pytest.mark.parametrize("said,model,expected", [
    ("Drive forward half a metre", [act("forward", 2)], [("forward", 0.5)]),
    ("Go forward 30 centimetres", [act("forward", 0.5)], [("forward", 0.3)]),
    ("Back up two metres", [act("back", 0.3)], [("back", 2.0)]),
    ("Turn left 45 degrees", [act("turn_left", 90)], [("turn_left", 45.0)]),
    ("Turn right forty five degrees then forward 1 m", [act("turn_right", 90), act("forward", 0.5)],
     [("turn_right", 45.0), ("forward", 1.0)]),
    ("Turn around", [act("turn_right", 90)], [("turn_right", 180.0)]),
    ("Drive forward", [act("forward", 0)], [("forward", 0.5)]),             # a default when nothing is said
    ("Turn left", [act("turn_left", 0)], [("turn_left", 90.0)]),
    ("Drive forward ten metres", [act("forward", 10)], [("forward", 3.0)]),  # capped per step
    ("Spin 720 degrees", [act("turn_left", 720)], [("turn_left", 360.0)]),
    ("Slide left a bit", [act("slide_left", -0.3)], [("slide_left", 0.3)]),   # a size, never negative
])
def test_wheel_numbers(agent, scripted, said, model, expected):
    scripted.plan = [model]
    p = agent.plan(said)
    assert [(a["do"], a["amount"]) for a in p.wheels] == expected


# ── "Again" and "the other way" come from the last move, not from the model ─

def test_again_repeats_the_last_move_exactly(agent, scripted):
    scripted.plan = [[act("forward", 0.5)], [act("forward", 0.3)]]       # the model shrinks it
    agent.plan("Go forward half a metre")
    assert [(a["do"], a["amount"]) for a in agent.plan("Okay, try that again.").wheels] == [("forward", 0.5)]


@pytest.mark.parametrize("said", ["Now the other way.", "Undo that.", "Turn in the opposite direction."])
def test_the_other_way_turns_the_last_move_around(agent, scripted, said):
    scripted.plan = [[act("turn_right", 90)], [act("turn_right", 90)]]   # the model repeats it instead
    agent.plan("Turn right")
    assert [(a["do"], a["amount"]) for a in agent.plan(said).wheels] == [("turn_left", 90.0)]


def test_the_other_way_undoes_a_sequence_backwards(agent, scripted):
    scripted.plan = [[act("forward", 0.5), act("turn_left", 90)], []]
    agent.plan("Go forward half a metre and turn left")
    assert [(a["do"], a["amount"]) for a in agent.plan("Back the way you came.").wheels] == [
        ("turn_right", 90.0), ("back", 0.5)]


def test_the_other_way_with_its_own_number_is_left_to_the_planner(agent, scripted):
    scripted.plan = [[act("turn_right", 90)], [act("turn_left", 90)]]
    agent.plan("Turn right")
    assert [(a["do"], a["amount"]) for a in agent.plan("Now the other way, 45 degrees.").wheels] == [
        ("turn_left", 45.0)]


@pytest.mark.parametrize("said,pick", [
    ("Don't go the other way.", "back"),
    ("What does 'the other way' mean?", "back"),
    ("If you went the other way, would you see the desk?", "back"),
    ("Did you follow me?", "follow"),
    ("Yesterday you said to go home.", "go_home"),
    ("Could you explain how to patrol?", "patrol"),
    ("Imagine you were on patrol.", "patrol"),
    ("Please do not turn left.", "turn_left"),
    ("Would you please not go home?", "go_home"),
    ("Don't stop following me.", "stop_mission"),
    ("Don't stop following me.", "follow"),
])
def test_talking_about_actions_cannot_issue_them(agent, scripted, said, pick):
    agent.last = ("Drive forward one metre.", [act("forward", 1)])
    scripted.plan = [[act(pick)]]
    p = agent.plan(said, running=["follow"])
    assert p.wheels == [] and p.skills == []


@pytest.mark.parametrize("said,pick", [
    ("Could you follow me, please?", "follow"),
    ("If you don't mind, could you turn left?", "turn_left"),
    ("Would you mind going home?", "go_home"),
    ("Do you mind going on patrol?", "patrol"),
    ("Did you follow me yesterday? Please go home.", "go_home"),
    ("Don't follow me, but please go home.", "go_home"),
])
def test_polite_direct_requests_still_run(agent, scripted, said, pick):
    scripted.plan = [[act(pick)]]
    p = agent.plan(said)
    assert [a["do"] for a in p.wheels + p.skills] == [pick]


def test_again_with_nothing_before_it_moves_nothing(agent, scripted):
    scripted.plan = [[act("turn_left", 90)]]
    assert agent.plan("Again.").wheels == []


@pytest.mark.parametrize("said", ["Did you turn?", "Which way did you just turn?", "How far did you go forward?",
                                  "Have you moved at all since I got here?"])
def test_asking_what_he_did_is_not_asking_him_to_do_it(agent, scripted, said):
    scripted.plan = [[act("turn_left", 90), act("forward", 0.5)]]
    assert agent.plan(said).wheels == []


def test_stop_ends_a_wheel_sequence(agent, scripted):
    scripted.plan = [[act("forward", 1), act("stop"), act("back", 1)]]
    assert [a["do"] for a in agent.plan("forward then stop, then back").wheels] == ["forward", "stop"]


# ── Evidence: nothing runs that the user didn't ask for ─────────────────────

@pytest.mark.parametrize("said,do,kept", [
    ("Flip a coin", "flip_coin", True),
    ("Turn around", "flip_coin", False),
    ("Back up a bit", "volume_up", False),
    ("I can barely hear you", "volume_up", True),
    ("Set a timer for 5 minutes", "set_timer", True),
    ("What's 6 times 7?", "calculate", True),
    ("Hello there", "forward", False),                 # a drive nobody asked for
    ("Come here", "forward", True),
    ("Tell me a joke", "turn_left", False),
    ("Turn left", "turn_left", True),
    ("What's in front of you?", "look", True),
    ("Tell me a joke", "look", False),
    ("Have you seen my keys?", "recall", True),
    ("Good morning", "patrol", False),
    ("Go on patrol", "patrol", True),
    ("Follow me", "follow", True),
    ("Go back to your dock", "go_home", True),
    ("What's the time?", "go_home", False),
    ("This is Bob", "remember_person", True),
    ("Who's here?", "who_is_here", True),
    ("Keep watch while I'm out", "sentry", True),
    ("Good night", "sentry", False),
    ("Do a detective round", "detective", True),
    ("Let's play hide and seek", "hide_and_seek", True),
    ("What was next to the mug?", "recall", True),
])
def test_evidence(agent, scripted, said, do, kept):
    scripted.plan = [[act(do, 1)]]
    p = agent.plan(said)
    assert bool(p.wheels + p.skills + p.tools) is kept


def test_previous_request_shown_only_when_referred_to(agent, scripted):
    scripted.plan = [[act("turn_left", 90)], [], []]
    agent.plan("Turn left")
    agent.plan("Again")
    again = [c for c in scripted.calls if c.get("which") == "wheels"][-1]["messages"][-1]["content"]
    assert again == '(Previous request: "Turn left" It did: turn_left 90.) Again'
    agent.plan("Tell me a joke")
    fresh = [c for c in scripted.calls if c.get("which") == "wheels"][-1]["messages"][-1]["content"]
    assert fresh == "Tell me a joke"


def test_plan_garbage_means_no_actions(agent, scripted):
    def broken(messages, schema, *a):
        if "actions" in schema["properties"]:
            return "not json", fake_response("not json")
        return scripted(messages, schema, *a)

    agent.brain.chat = broken
    p = agent.plan("Move!")
    assert p.wheels == [] and p.skills == [] and p.tools == []


@pytest.mark.parametrize("said,model_text,expected", [
    ("This is Bob", "Bob", "Bob"),
    ("This is Bob", "Charlie", "Bob"),            # a name the user didn't say loses to the one they did
    ("I'm Alice, remember my face", "", "Alice"),
    ("Remember my face", "Alice", ""),            # nobody named: no name made up
])
def test_names_for_faces_come_from_the_user(agent, scripted, said, model_text, expected):
    scripted.plan = [[act("remember_person", 0, model_text)]]
    p = agent.plan(said)
    assert p.skills[0]["text"] == expected


@pytest.mark.parametrize("said,expected", [
    ("Who's here?", [("who_is_here", "")]),
    ("Is anyone in the room?", [("who_is_here", "")]),
    ("Who can you see?", [("who_is_here", "")]),
    ("Where's my phone?", [("recall", "phone")]),
    ("Have you seen my blue glasses?", [("recall", "blue glasses")]),
    ("Where did I leave the remote?", [("recall", "remote")]),
    ("Who wrote Hamlet?", []),
    ("Where is the nearest shop in town and how do I get there from here quickly?", []),
])
def test_plain_questions_run_their_skill_even_if_the_planner_missed_them(agent, scripted, said, expected):
    scripted.plan = [[]]
    assert [(s["do"], s["text"]) for s in agent.plan(said).skills] == expected


def test_a_planned_skill_is_not_doubled(agent, scripted):
    scripted.plan = [[act("recall", 0, "phone")]]
    assert [s["do"] for s in agent.plan("Where's my phone?").skills] == ["recall"]


def test_follow_me_has_no_name(agent, scripted):
    scripted.plan = [[act("follow", 0, "me")]]
    assert agent.plan("Follow me").skills[0]["text"] == ""


# ── Speak ───────────────────────────────────────────────────────────────────

def test_speak_once_with_the_mood_steps_mood(agent, scripted):
    scripted.speak = [{"mood": "dry", "say": "Evening. The floor is all yours."}]
    line = agent.speak("Hi", mood="pleased")
    assert (line.mood, line.say) == ("pleased", "Evening. The floor is all yours.") and len(scripted.speaks()) == 1


def test_system_prompt_is_byte_identical_between_turns(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "First line here."}, {"mood": "neutral", "say": "Second one now."}]
    a = agent.speak("Hi", context="It is Thursday 26 November 2026, 7:05 pm. Battery 80%.", memory=["They like jazz"])
    agent.remember("Hi", a.mood, a.say)
    agent.speak("And now?", context="It is Thursday 26 November 2026, 7:06 pm. Battery 79%.")
    first, second = scripted.speaks()
    assert first["messages"][0]["content"] == second["messages"][0]["content"]
    # everything before the per-turn note is a prefix of the next turn: Ollama can reuse it
    assert second["messages"][: len(first["messages"]) - 2] == first["messages"][:-2]
    now = first["messages"][-2]
    assert now["role"] == "system" and "7:05 pm" in now["content"] and "They like jazz" in now["content"]
    assert first["messages"][-1] == {"role": "user", "content": "Hi"}


def test_speak_knows_what_the_wheels_did(agent, scripted):
    agent.speak("Come here", did="drove forward 0.5 m")
    assert "What your wheels did just now: drove forward 0.5 m" in scripted.speaks()[0]["messages"][-1]["content"]


def test_speak_states_results(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "391. Easy."}]
    line = agent.speak("17 times 23?", results=["17*23 = 391"])
    assert "must state clearly" in scripted.speaks()[0]["messages"][-1]["content"] and line.say == "391. Easy."


def test_memory_results_are_not_recited(agent, scripted):
    agent.speak("I'm learning guitar", results=["remembered: They are learning guitar"])
    content = scripted.speaks()[0]["messages"][-1]["content"]
    assert "You saved this about the user: They are learning guitar" in content and "must state" not in content


def test_scene_goes_in_as_words(agent, scripted):
    scripted.speak = [{"mood": "curious", "say": "A red shoe on the rug."}]
    line = agent.speak("What do you see?", scene="a hallway; things: red shoe, rug; people: 0", mood="neutral")
    assert "What your camera saw just now" in scripted.speaks()[0]["messages"][-1]["content"]
    assert line.mood == "curious"            # a look can change the mood


def test_history_holds_only_what_was_said(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Done. Half a metre closer."}]
    line = agent.speak("Come here", did="drove forward 0.5 m")
    agent.remember("Come here", line.mood, line.say)
    agent.speak("Again")
    msgs = scripted.speaks()[-1]["messages"]
    assert {"role": "user", "content": "Come here"} in msgs        # no notes replayed


def test_history_capped(agent, scripted):
    for i in range(30):
        agent.remember(f"m{i}", "neutral", f"line {i}")
    assert len(agent.history) == 10 and agent.history[0][0] == "m20"


def test_reset_forgets(agent, scripted):
    agent.plan("Turn left")
    agent.remember("x", "neutral", "y")
    agent.reset()
    assert agent.last is None and agent.history == []


def test_retry_once_with_a_nudge_then_a_hotter_draft(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "As an AI language model I can't."},
                      {"mood": "dry", "say": "Not my department."}]
    line = agent.speak("Can you sing?")
    calls = scripted.speaks()
    assert line.say == "Not my department." and len(calls) == 2
    assert calls[1]["temperature"] > calls[0]["temperature"]
    assert any("broke character" in m["content"] for m in calls[1]["messages"] if m["role"] == "system")
    assert line.steps[0]["guard"] == "broke character"
    assert {"name": "in character", "passed": False, "note": "broke character", "draft": 1} in line.checks


def test_calling_the_user_noir_is_repaired_without_a_retry(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Good morning, Noir. Floors are quiet."}]
    line = agent.speak("Good morning!")
    assert line.say == "Good morning. Floors are quiet." and len(scripted.speaks()) == 1


def test_broken_json_recovered(agent, scripted):
    scripted.speak = ['{"mood": "dry", "say": "Half a thou']
    line = agent.speak("Hi")
    assert line.say == "Half a thou" and not line.valid


def test_long_line_trimmed(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": " ".join(f"Sentence number {w} has a few words in it." for w in
                                                          ("one", "two", "three", "four", "five", "six"))}]
    line = agent.speak("Talk")
    assert len(line.say.split()) <= MAX_WORDS and line.say.endswith(".")


# ── Fallbacks, in order of what matters most ────────────────────────────────

def test_fallback_states_the_result_plainly(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Done."}, {"mood": "neutral", "say": "All set."}]
    line = agent.speak("Set a timer for ten minutes", results=["timer set: 10 minutes"])
    assert line.say == "Timer set: 10 minutes." and line.fallback


def test_fallback_reports_a_blocked_move(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Done."}, {"mood": "neutral", "say": "Moved."}]
    line = agent.speak("Go forward half a metre",
                       results=["drove forward 0.2 of 0.5 m and stopped: something is in the way"])
    assert line.say == "I drove forward 0.2 of 0.5 m and stopped: something is in the way."


def test_fallback_for_an_empty_recall(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "They're on the table."},
                      {"mood": "neutral", "say": "Try the kitchen."}]
    line = agent.speak("Have you seen my keys?", results=["haven't seen keys"])
    assert line.say == "I have no recorded sighting to go on."


def test_empty_sighting_cannot_inherit_another_subjects_place(agent, scripted):
    agent.remember("Where are my keys?", "neutral", "In the study at three, beside the book.",
                   "last saw keys today at 3 pm in the study")
    scripted.speak = [{"mood": "neutral", "say": "They were beside the book in the study at three."}]
    line = agent.speak("And my glasses?", results=["haven't seen glasses"], context="The nearest thing is 2.77 m away.")
    assert line.say == "I have no recorded sighting to go on."
    assert not any(call["kind"] == "speak" for call in scripted.calls)
    agent.speak("And the time?", results=["haven't seen glasses", "the time is 4:10 pm"])
    assert any(call["kind"] == "speak" for call in scripted.calls)


def test_fallback_acknowledges_the_move(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Turn left"}, {"mood": "neutral", "say": "Turn left."}]
    assert agent.speak("Turn left", did="turned left 90 degrees").say == "Done. I turned left 90 degrees."


def test_fallback_says_what_he_saw(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Look"}, {"mood": "neutral", "say": "Look."}]
    line = agent.speak("Look", scene="a hallway floor; things: red shoe; people: 0; answer to the question: A red shoe")
    assert line.say == "A red shoe."


def test_answers_share_plain_words_with_questions(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "A red shoe on a rug in front of me."}]
    line = agent.speak("What do you see in front of you?", scene="a hallway; things: red shoe, rug; people: 0")
    assert line.say == "A red shoe on a rug in front of me." and len(scripted.speaks()) == 1


def test_fallback_admits_no_internet(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Sunny and warm."}, {"mood": "neutral", "say": "Rain later."}]
    assert "internet" in agent.speak("What's the weather like?").say.lower()


def test_fallback_asks_again_on_too_little(agent, scripted):
    scripted.speak = [{"mood": "neutral", "say": "Move forward"}, {"mood": "neutral", "say": "Move forward."}]
    assert agent.speak("Move forward").say == "Say that again?"


def test_fallback_for_chat_is_a_dry_comeback(agent, scripted):
    scripted.speak = [{"mood": "dry", "say": "Shut up."}, {"mood": "dry", "say": "Shut up!"}]
    assert agent.speak("Shut the fuck up already").say in _COMEBACKS


def test_model_down_says_so(agent):
    from types import SimpleNamespace
    agent.brain.chat = lambda *a: ("", SimpleNamespace(eval_count=0, failed=True))
    line = agent.speak("Tell me about the hallway")
    assert (line.mood, line.say) == NO_MODEL


def test_model_down_still_gives_tool_answers(agent):
    from types import SimpleNamespace
    agent.brain.chat = lambda *a: ("", SimpleNamespace(eval_count=0, failed=True))
    assert agent.speak("What time is it?", results=["the time is 7:05 pm"]).say == "It's 7:05 pm."


def test_the_line_step_carries_no_example_replies(agent, scripted):
    # Example lines were copied out as text ("who are you" got the example's answer verbatim),
    # so the line is written from the persona, the rules and the conversation alone.
    assert SPEAK_SHOTS == []
    agent.speak("Who are you?")
    messages = scripted.speaks()[0]["messages"]
    assert [m["role"] for m in messages] == ["system", "user"]


def test_copying_an_example_line_is_retried_if_examples_come_back(agent, scripted, monkeypatch):
    example = ("Who are you?", "dry", "Noir. A small rover with a camera and a long memory for floors.")
    monkeypatch.setattr("src.agent.SPEAK_SHOTS", [example])
    scripted.speak = [{"mood": "neutral", "say": example[2]}, {"mood": "neutral", "say": "Just a rover."}]
    assert agent.speak("Describe your evening").say == "Just a rover."


@pytest.mark.parametrize("text,action", [
    ("Do not start a timer for five minutes.", "set_timer"),
    ("My notes say “turn around.” I am reading them aloud.", "remember"),
    ("The recipe says “forget my birthday”.", "forget"),
    ("Please don't turn up the volume.", "volume_up"),
])
def test_mentioned_side_effects_are_not_requested_actions(agent, scripted, text, action):
    scripted.plan = [[act(action, 300, "notes")]]
    p = agent.plan(text)
    assert not p.tools and not p.skills and not p.wheels
