"""Who may drive him. The old build let any page in any browser drive the robot; these prove
this one does not: other pages, foreign host names and unpaired phones are all refused, on the
routes and on every socket."""

from __future__ import annotations

import json

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from src.server import CODE_TRIES, CODE_TTL_S, PAIR_COOKIE, Access, create_app
from tests.server.conftest import HERE, LAN_HOST, LOCAL, PHONE

LAN = f"http://{LAN_HOST}:8012"
LAN_WS = f"ws://{LAN_HOST}:8012"
LAN_ORIGIN = {"origin": LAN}
EVIL = {"origin": "https://evil.example"}
SOCKETS = ("/ws/events", "/ws/video", "/ws/audio")


def refused_socket(c: TestClient, url: str, headers: dict) -> int:
    with pytest.raises(WebSocketDisconnect) as e:
        with c.websocket_connect(url, headers=headers) as ws:
            ws.receive_text()
    return e.value.code


def pair_phone(api, access) -> str:
    """Show a code on this computer, type it on the phone; returns the phone's cookie."""
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        code = here.post("/api/pair/start").json()["code"]
    with TestClient(api, base_url=LAN, client=PHONE) as phone:
        r = phone.post("/api/pair", json={"code": code})
        assert r.status_code == 200 and r.json() == {"ok": True}
        return r.cookies[PAIR_COOKIE]


# ── This computer, app bound to 127.0.0.1 ───────────────────────────────────

def test_this_computer_is_allowed(client):
    assert client.get("/api/state").status_code == 200
    with client.websocket_connect("ws://127.0.0.1:8012/ws/events") as ws:      # a script: no Origin
        assert json.loads(ws.receive_text())["type"] == "hello"


def test_another_page_cannot_drive_him(client, noir):
    for path in ("/api/stop", "/robot/move", "/api/say"):
        r = client.post(path, headers=EVIL, json={"x": 0, "y": 1, "rotate": 0, "duration_ms": 400, "text": "hi"})
        assert r.status_code == 403 and r.json()["ok"] is False, path
    # a no-cors form post: the browser marks it cross-site
    r = client.post("/robot/move", headers={"sec-fetch-site": "cross-site"},
                    content=b'{"x": 0, "y": 1, "rotate": 0, "duration_ms": 400}')
    assert r.status_code == 403
    r = client.post("/api/stop", headers={"origin": "null"})
    assert r.status_code == 403
    assert not noir.motion.state().latched and noir.robot.sensors().speed == 0.0
    for path in SOCKETS:
        assert refused_socket(client, "ws://127.0.0.1:8012" + path, EVIL) == 4403, path


def test_a_rebound_host_name_is_refused(noir):
    """DNS rebinding: evil.example made to point at 127.0.0.1. Origin and Host agree, and the
    request comes from this computer, but the name is not ours."""
    api = create_app(noir, start=False)
    with TestClient(api, base_url="http://evil.example:8012", client=HERE) as c:
        r = c.post("/api/stop", headers={"origin": "http://evil.example:8012"})
        assert r.status_code == 403
        assert refused_socket(c, "ws://evil.example:8012/ws/events", {"origin": "http://evil.example:8012"}) == 4403
    assert not noir.motion.state().latched


def test_without_lan_nobody_else_gets_in(noir):
    api = create_app(noir, start=False)
    with TestClient(api, base_url=LOCAL, client=PHONE) as c:
        assert c.get("/api/state").status_code == 403
        assert c.post("/api/pair", json={"code": "123456"}).status_code == 403
    with TestClient(api, base_url=LOCAL, client=HERE) as c:
        r = c.post("/api/pair/start")
        assert r.status_code == 409 and "--lan" in r.json()["why"]


# ── --lan: phones need the cookie ───────────────────────────────────────────

def test_lan_without_cookie_is_refused_everywhere_but_the_page(lan, noir):
    api, _access, _clock = lan
    with TestClient(api, base_url=LAN, client=PHONE) as phone:
        assert phone.get("/").status_code == 200                       # the page loads
        assert phone.get("/js/api.js").status_code == 200
        for method, path in (("GET", "/api/state"), ("POST", "/api/stop"), ("POST", "/robot/move"),
                             ("GET", "/api/memory/things"), ("GET", "/api/frames/1.jpg"),
                             ("POST", "/api/setup/turn_check")):
            r = phone.request(method, path, headers=LAN_ORIGIN, json={"x": 0, "y": 1, "rotate": 0})
            assert r.status_code == 401 and "Pair" in r.json()["why"], path
        for path in SOCKETS:
            assert refused_socket(phone, LAN_WS + path, LAN_ORIGIN) == 4401, path
    assert not noir.motion.state().latched


def test_this_computer_needs_no_cookie_on_lan(lan):
    api, _, _ = lan
    with TestClient(api, base_url=LAN, client=(LAN_HOST, 50002)) as here:   # its own LAN address
        assert here.get("/api/state").status_code == 200
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        assert here.get("/api/state").status_code == 200


def test_pairing_lets_a_phone_in(lan, noir):
    api, access, _ = lan
    cookie = pair_phone(api, access)
    with TestClient(api, base_url=LAN, client=PHONE, cookies={PAIR_COOKIE: cookie}) as phone:
        assert phone.get("/api/state").status_code == 200
        assert phone.post("/robot/stop", headers=LAN_ORIGIN).json() == {"ok": True}
        hdr = {**LAN_ORIGIN, "cookie": f"{PAIR_COOKIE}={cookie}"}
        with phone.websocket_connect(LAN_WS + "/ws/events", headers=hdr) as ws:
            assert json.loads(ws.receive_text())["type"] == "hello"
        # The cookie does not lift the origin rule
        assert refused_socket(phone, LAN_WS + "/ws/events", {**EVIL, "cookie": f"{PAIR_COOKIE}={cookie}"}) == 4403
        assert phone.post("/api/stop", headers=EVIL).status_code == 403
        # A phone may not hand out codes or see the other phones
        assert phone.post("/api/pair/start").status_code == 403
        assert phone.get("/api/pair/devices").status_code == 403
    with TestClient(api, base_url=LAN, client=PHONE, cookies={PAIR_COOKIE: "made-up"}) as stranger:
        assert stranger.get("/api/state").status_code == 401


def test_devices_are_listed_kept_and_forgotten(lan, tmp_path):
    api, access, _ = lan
    cookie = pair_phone(api, access)
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        devices = here.get("/api/pair/devices").json()
        assert len(devices) == 1 and set(devices[0]) == {"id", "name", "paired_at", "last_seen"}
    saved = json.loads((tmp_path / "paired.json").read_text())
    assert cookie not in json.dumps(saved)                              # only a hash is kept
    assert Access(lan=True, path=tmp_path / "paired.json", hosts={LAN_HOST}).devices()[0]["id"] == devices[0]["id"]
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        assert here.post(f"/api/pair/devices/{devices[0]['id']}/forget").json() == {"ok": True}
        assert here.post("/api/pair/devices/nope/forget").status_code == 404
    with TestClient(api, base_url=LAN, client=PHONE, cookies={PAIR_COOKIE: cookie}) as phone:
        assert phone.get("/api/state").status_code == 401


def test_a_code_works_once_and_expires(lan):
    api, access, clock = lan
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        started = here.post("/api/pair/start").json()
    assert set(started) == {"code", "address", "expires"} and len(started["code"]) == 6
    assert started["expires"] == clock["now"] + CODE_TTL_S
    with TestClient(api, base_url=LAN, client=PHONE) as phone:
        assert phone.post("/api/pair", json={"code": started["code"]}).status_code == 200
        assert phone.post("/api/pair", json={"code": started["code"]}).status_code == 403   # used
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        code = here.post("/api/pair/start").json()["code"]
    clock["now"] += CODE_TTL_S + 1
    with TestClient(api, base_url=LAN, client=PHONE) as phone:
        r = phone.post("/api/pair", json={"code": code})
        assert r.status_code == 403 and PAIR_COOKIE not in r.cookies


def test_wrong_codes_withdraw_the_code(lan):
    api, access, _ = lan
    with TestClient(api, base_url=LOCAL, client=HERE) as here:
        code = here.post("/api/pair/start").json()["code"]
    wrong = f"{(int(code) + 1) % 10 ** 6:06d}"
    with TestClient(api, base_url=LAN, client=PHONE) as phone:
        for _ in range(CODE_TRIES):
            assert phone.post("/api/pair", json={"code": wrong}).status_code == 403
        assert phone.post("/api/pair", json={"code": code}).status_code == 403    # withdrawn


def test_tls_pairing_advertises_https_and_sets_secure_cookie(lan):
    api, _, _ = lan
    with TestClient(api, base_url=LOCAL.replace("http:", "https:"), client=HERE) as here:
        pairing = here.post("/api/pair/start").json()
        assert pairing["address"].startswith("https://")
    with TestClient(api, base_url=LAN.replace("http:", "https:"), client=PHONE) as phone:
        response = phone.post("/api/pair", json={"code": pairing["code"]})
        assert response.is_success and "secure" in response.headers["set-cookie"].lower()
        assert phone.get("/api/state").is_success
