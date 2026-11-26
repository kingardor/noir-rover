"""The wake matcher: "Noir" and the ways speech-to-text writes it, and the words that are not him."""

import pytest

from src.audio.wake import WakeMatcher, sound_key

m = WakeMatcher(["noir"])


@pytest.mark.parametrize("text,command", [
    ("Noir, turn left.", "turn left."),
    ("Hey Noir what do you see", "what do you see"),
    ("Hey, noir?", ""),
    ("OK noir follow me", "follow me"),
    ("Noire, drive forward.", "drive forward."),
    ("Nwar, what's ahead?", "what's ahead?"),
    ("No-are, look around.", "look around."),
    ("Nuar, stop.", "stop."),
    ("Noirr, come here", "come here"),
    ("No, Noir, turn back.", "turn back."),
    ("Noïr, go home", "go home"),
    # how lfm3-omni actually wrote "Noir" from its own voices
    ("Nor drive forward half a meter and then turn left.", "drive forward half a meter and then turn left."),
    ("Hey, Noor, what do you see in front of you?", "what do you see in front of you?"),
    ("Noah. Stop.", "Stop."),
    ("Noah, turn left.", "turn left."),
])
def test_addressed(text, command):
    assert m.match(text) == command


@pytest.mark.parametrize("text", [
    "No, I don't think so",
    "No are you sure?",
    "Nor are they coming",
    "North is that way",
    "Now are you ready?",
    "Nora, come here",
    "Noah is in the kitchen",
    "Nor do I",
    "I like it, nor do I mind",
    "I watched a film noir yesterday",      # mentioned in passing
    "Noir's battery is low",                # possessive: about him, not to him
    "Nowhere to go",
    "",
])
def test_not_addressed(text):
    assert m.match(text) is None


@pytest.mark.parametrize("word", ["noir", "noire", "nwar", "nuar", "no-are", "nwahr", "noirr"])
def test_sound_key(word):
    assert sound_key(word) == "nwar"


@pytest.mark.parametrize("word", ["no", "nor", "north", "nora", "noah", "now"])
def test_sound_key_of_near_misses(word):
    assert sound_key(word) != "nwar"


def test_custom_names():
    assert WakeMatcher(["noir", "rover"]).match("Rover, turn left") == "turn left"
    assert WakeMatcher(["buddy"]).match("Buddy, dance") == "dance"


def test_nearest_flags_near_misses():
    assert m.nearest("I told noire about it") >= 0.8
    assert m.nearest("random chatter") < 0.5


def test_now_with_a_pause_and_a_request_is_his_name():
    """lfm3-omni writes "Noir, drive forward" as "Now, drive forward" about as often as "Nor
    drive forward". It counts only with the pause and a request after it."""
    from src.audio.wake import WakeMatcher

    wm = WakeMatcher(["noir"])
    assert wm.match("Now, drive forward half a meter and then turn left.") == "drive forward half a meter and then turn left."
    assert wm.match("Hey, now, what do you see?") == "what do you see?"
    for not_him in ("Now drive forward.", "Now, I think we should go.", "Now, let's eat.", "Now, the mug is gone.",
                    "Now.", "Now, there it is.", "Right now, stop.", "And now, turn left."):
        assert wm.match(not_him) is None, not_him
