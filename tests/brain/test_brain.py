"""The model client: constrained calls, one retry on broken JSON, never raising, the scene
and boxes it returns, embeddings, and the background gate."""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from src import brain as brain_mod
from src.brain import Brain, clean_label, parse_boxes, parse_scene
from src.contracts import Scene


class FakeClient:
    """Answers chat calls from a list, recording each one."""

    def __init__(self, *answers):
        self.answers = list(answers)
        self.calls = []

    def chat(self, **kw):
        self.calls.append(kw)
        answer = self.answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return SimpleNamespace(message=SimpleNamespace(content=answer), eval_count=5)


def test_schema_and_keep_alive_are_sent():
    client = FakeClient('{"a": 1}')
    raw, res = Brain(client=client).chat([{"role": "user", "content": "x"}], {"type": "object"}, 0.0, 10)
    assert raw == '{"a": 1}' and client.calls[0]["format"] == {"type": "object"}
    assert client.calls[0]["keep_alive"] and client.calls[0]["options"] == {"temperature": 0.0, "num_predict": 10}


def test_broken_json_is_asked_for_once_more():
    client = FakeClient('{"say": "cut sho', '{"say": "whole"}')
    raw, _ = Brain(client=client).chat([], {"type": "object"}, 0.0, 10)
    assert raw == '{"say": "whole"}' and len(client.calls) == 2


def test_only_once_more():
    client = FakeClient('{"say": "cut', '{"say": "cut again')
    raw, _ = Brain(client=client).chat([], {"type": "object"}, 0.0, 10)
    assert raw == '{"say": "cut again' and len(client.calls) == 2


def test_free_text_is_not_retried():
    client = FakeClient("just words")
    assert Brain(client=client).chat([], None, 0.0, 10)[0] == "just words" and len(client.calls) == 1


def test_model_down_never_raises():
    b = Brain(client=FakeClient(ConnectionError("refused")))
    raw, res = b.chat([], {"type": "object"}, 0.0, 10)
    assert raw == "" and res.failed and "refused" in b.last_error
    assert Brain(client=FakeClient(ConnectionError("x"))).write("sys", "user") == ""


def test_write_passes_images():
    client = FakeClient("A line.")
    assert Brain(client=client).write("sys", "user", images=[b"\xff\xd8"]) == "A line."
    assert client.calls[0]["messages"][1]["images"] == [b"\xff\xd8"]


def test_scene_with_a_question():
    answer = {"caption": "A hallway floor.", "objects": ["A red shoe.", "the rug", "a very long sentence about a cable",
                                                         "red shoe"],
              "people": 2, "hazard": "cable", "relations": [{"thing": "a shoe", "predicate": "on", "other": "the rug"}],
              "answer": "A red shoe."}
    client = FakeClient(json.dumps(answer))
    scene, said = Brain(client=client).scene(b"\xff\xd8", "What's on the floor?")
    assert scene == Scene(caption="A hallway floor.", objects=["red shoe", "rug"], people=2, hazard="cable",
                          relations=[["shoe", "on", "rug"]])
    assert said == "A red shoe."
    assert "answer" in client.calls[0]["format"]["properties"]
    assert client.calls[0]["messages"][1]["images"] == [b"\xff\xd8"]


def test_scene_system_prompt_is_the_same_with_and_without_a_question():
    client = FakeClient('{"caption": "x"}', '{"caption": "y", "answer": "z"}')
    b = Brain(client=client)
    b.scene(b"j")
    b.scene(b"j", "what?")
    assert client.calls[0]["messages"][0] == client.calls[1]["messages"][0]
    assert "answer" not in client.calls[0]["format"]["properties"]


def test_the_answer_comes_first_in_the_schema():
    client = FakeClient('{"answer": "a mug", "caption": "x"}')
    Brain(client=client).scene(b"j", "what?")
    assert list(client.calls[0]["format"]["properties"])[0] == "answer"


def test_a_scene_cut_short_twice_keeps_what_was_written():
    cut = ('{"answer": "A red mug.", "caption": "A desk and a mug.", "objects": ["desk", "mug"], "people": 0, '
           '"hazard": "none", "relations": [{"thing": "mug", "predicate": "on", "oth')
    scene, answer = Brain(client=FakeClient(cut, cut)).scene(b"j", "What's there?")
    assert answer == "A red mug." and scene.caption == "A desk and a mug." and scene.objects == ["desk", "mug"]


def test_scene_failure_is_empty():
    assert Brain(client=FakeClient("nope", "still nope")).scene(b"j", "q") == (Scene(), None)
    assert Brain(client=FakeClient(TimeoutError())).scene(b"j") == (Scene(), None)


def test_parse_scene_cleans_bad_values():
    s = parse_scene({"people": "lots", "hazard": "lava", "objects": None, "relations": ["x", {"thing": "a"}]})
    assert s.people == 0 and s.hazard == "none" and s.objects == [] and s.relations == []


@pytest.mark.parametrize("raw,label", [("A red mug.", "red mug"), ("the cat", "cat"), ("Two chairs", "chairs"),
                                        ("one two three four five", None), ("!!", None)])
def test_clean_label(raw, label):
    assert clean_label(raw) == label


def test_locate_returns_fractions_for_named_things_only():
    items = [{"bbox_2d": [583, 131, 999, 571], "label": "red mug"},
             {"bbox_2d": [18, 821, 262, 571], "label": "person"},      # y given backwards
             {"bbox_2d": [0, 583, 192, 813], "label": "circle"}]       # not asked for: dropped
    client = FakeClient(json.dumps(items))
    boxes = Brain(client=client).locate(b"j", ["mug", "person"])
    assert [(b.label, b.kind) for b in boxes] == [("mug", "thing"), ("person", "person")]
    assert (boxes[0].x1, boxes[0].y1, boxes[0].x2, boxes[0].y2) == (0.583, 0.131, 0.999, 0.571)
    assert boxes[1].y1 < boxes[1].y2
    assert "Detect mug, person" in client.calls[0]["messages"][0]["content"]


def test_parse_boxes_ignores_junk():
    assert parse_boxes("nope", ["mug"]) == [] and parse_boxes([{"bbox_2d": [1, 2], "label": "mug"}], ["mug"]) == []
    assert parse_boxes([{"bbox_2d": [0.1, 0.1, 0.4, 0.5], "label": "mug"}], ["mug"])[0].x2 == 0.4   # fractions


def test_embeddings(monkeypatch):
    sent = []

    class Resp:
        def raise_for_status(self):
            pass

        def json(self):
            return {"embeddings": [[0.1, 0.2]] * len(sent[-1]["input"])}

    monkeypatch.setattr(brain_mod.httpx, "post", lambda url, json, timeout: sent.append(json) or Resp())
    b = Brain(client=FakeClient())
    assert b.embed_texts(["a red mug", "keys"]) == [[0.1, 0.2], [0.1, 0.2]]
    assert sent[-1]["model"] == brain_mod.EMBED_MODEL and sent[-1]["input"] == ["a red mug", "keys"]
    assert len(b.embed_images([b"\xff\xd8"])) == 1 and set(sent[-1]["input"][0]) == {"image"}
    assert b.embed_texts([]) == []


def test_embedding_failure_is_empty(monkeypatch):
    def boom(*a, **k):
        raise ConnectionError("down")
    monkeypatch.setattr(brain_mod.httpx, "post", boom)
    assert Brain(client=FakeClient()).embed_images([b"j"]) == []


def test_background_gate():
    b = Brain(client=FakeClient())
    assert b.background_ok()
    b.turn_started()
    assert not b.background_ok()
    b.turn_done()
    assert b.background_ok()
    b.turn_done()                                  # never below zero
    assert b.background_ok()
