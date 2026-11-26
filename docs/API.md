# App API

What the browser and the app say to each other. The app listens on port 8012. Everything is
same-origin; a phone on the network needs a pairing cookie first (see Access).

Conventions: JSON everywhere. Times are Unix seconds. Distances in metres, angles in degrees,
`left` positive. A failed request returns `{"ok": false, "why": "plain sentence"}` with a 4xx
status; the UI shows `why` as it is.

## Sockets

### `/ws/video`
Server to browser, binary only: 8 bytes (big-endian float64, the frame's timestamp) followed
by the JPEG. Newest frame only; a slow browser skips frames, it never queues them.

### `/ws/events`
Server to browser: one JSON event per message, `{"type", "ts", ...}` (table below). On connect
the server sends `{"type": "hello", "state": <GET /api/state>}`.

Browser to server, for things that must be fast:

| Message | Meaning |
|---|---|
| `{"type": "drive", "forward", "right", "turn_left"}` | Each -1..1. Send at 20-30 Hz while a key or stick is held; stop sending to stop |
| `{"type": "stop"}` | Stop and latch |
| `{"type": "gear", "gear": "fine" \| "cruise" \| "boost"}` | Saved as the `gear` setting; a `motion` event follows |
| `{"type": "ping", "t"}` | Echoed as `{"type": "pong", "t"}` for the link readout |

### `/ws/audio`
Microphone in, his voice out. Browser sends 16 kHz mono 16-bit PCM as binary, and JSON control
messages `{"type": "ptt", "down": bool}`. Server sends JSON `{"type": "audio", "id", "seq",
"sample_rate"}` followed by one binary WAV chunk per sentence, and `{"type": "audio_end", "id"}`.

The first browser to send microphone samples owns capture. Pressing push-to-talk in another
browser transfers capture and discards the old microphone's partial utterance. Disconnecting
the owner releases capture. Replies play on the active microphone's browser, with the latest
connected speaker as a fallback for subsequent lines.

## Events

| `type` | Fields | Sent when |
|---|---|---|
| `telemetry` | `sensors` (Sensors), `link` (Link) | 5 times a second |
| `motion` | `state` (MotionState) | Whenever it changes |
| `voice` | `state`: idle \| listening \| thinking \| speaking, `heard`: text so far | State changes and while listening |
| `turn.start` | `id`, `text`, `source`: voice \| typed | He starts answering |
| `turn.step` | `id`, `step`: `{key, kind, label, detail, status: run \| done \| fail, ms}` | A step starts or finishes (same `key` updates the row) |
| `turn.say` | `id`, `text`, `mood` | His line is ready (before audio) |
| `turn.end` | `id`, `total_ms`, `first_sound_ms` | The turn is over |
| `look` | `look` (Look without the JPEG), `boxes` | He looked, on purpose or in the background. `look.frame_id` is a memory frame id: `GET /api/frames/{frame_id}.jpg` shows it |
| `faces` | `faces` ([FaceSeen]) | Visible faces or their positions changed |
| `memory` | `new` ([Sighting]) | Something new was stored |
| `mission` | `state` (see /api/missions) | Any mission starts, stops or reports |
| `notice` | `level`: info \| warn \| bad, `text`; optional `kind` (`arrival` when someone he knows comes back), `name`, `person_id` | Something the user should see once |
| `setup` | `checks` (the `GET /api/setup` shape) | A setup check changed |

The dataclasses (Sensors, Link, MotionState, MoveResult, Scene, Box, FaceSeen, Look, Sighting)
are defined in `src/contracts.py`; their JSON is `to_dict()`.

## Requests

### State and driving
| | |
|---|---|
| `GET /api/state` | `{robot: "sim" \| "scout", link, sensors, motion, voice, missions, faces: [FaceSeen], model: {name, ready}, settings, version}` |
| `POST /api/stop` | Stop and latch |
| `POST /api/release` | Release a latched stop |
| `POST /api/cancel` | Cancel the precise move in progress |
| `POST /api/answer` `{id, allow, always}` | Reply to "Noir wants to move" |
| `POST /api/home` | Return to the dock (starts the `go_home` mission; 409 with `why` where the robot can't find its dock) |
| `POST /robot/move` `{x, y, rotate, duration_ms}` | For the controller driver and the keyboard script, in the old raw shape: `x` = right, `y` = forward (m/s), `rotate` = turn units, positive left |
| `POST /robot/stop` | Same as `/api/stop` without the latch |

`/robot/move` answers `{ok: true}`, or 409 with `why` while Stop is latched. `duration_ms`
defaults to 400 and is capped at 1000.

### Talking
| | |
|---|---|
| `POST /api/say` `{text}` | A typed message. The answer arrives as `turn.*` events. `{ok, id}` |
| `GET /api/turns?limit=20` | `[{id, ts, text, say, mood, total_ms}]`, newest first |
| `GET /api/turns/{id}` | The full record for the Lab: `{id, ts, text, source, say, mood, steps: [{key, kind, label, detail, start_ms, ms, tokens, raw}], checks: [{name, passed, note}], look: {frame_id, scene} \| null, first_sound_ms, total_ms}` |
| `POST /api/turns/reset` | Forget the conversation so far |

### Memory (Case file)
| | |
|---|---|
| `GET /api/memory/things?range=tonight\|week\|all&kinds=thing,person,event` | `[{id, kind, label, first_seen, last_seen, count, place, frame_id}]` |
| `GET /api/memory/graph?range=…` | `{nodes: [thing…], edges: [{a, b, predicate, count, last_ts}], counts: {sightings, things, people, since}}` |
| `GET /api/memory/things/{id}` | `{thing, sightings: [Sighting], connections: [{predicate, other: thing, note}], note}` |
| `GET /api/memory/search?q=` | `{hits: [Sighting], answer: str \| null}`. Hits include related captions and pictures. A last-seen answer requires the recorded subject name or alias. |
| `POST /api/memory/things/{id}/forget` | Removes it, its sightings and its pictures |
| `GET /api/frames/{frame_id}.jpg` | A saved frame. `?crop=x1,y1,x2,y2` (fractions) returns a crop |

### Casebook
| | |
|---|---|
| `GET /api/diary/days` | `[{date, distance_m, new_things, people, has_entry}]`, newest first |
| `GET /api/diary?date=YYYY-MM-DD` | `{date, title, paragraphs: [{text, cites: [n], sentences: [{text, cite}]}], cites: [{n, frame_id, label, ts}], stats: {distance_m, awake_s, people, new_things, conversations, battery_used}, timeline: [{ts, text, cite}], written_at, dropped, fallback}` or `{date, empty: true, line, stats, timeline, cites}`. `dropped`: sentences removed because the log didn't back them; `fallback`: "" or why the entry is the plain timeline; `line`: one sentence for an empty day. No `date` means today |
| `POST /api/diary/write` `{date}` | Write or rewrite the entry. Returns the same shape |
| `POST /api/diary/listen` `{date}` | He reads it aloud (409 with `why` when the day has no entry) |

### People
| | |
|---|---|
| `GET /api/people` | `{people: [{id, name, known: bool, first_seen, last_seen, count, photos, photo_ids, best_match, frame_id}], recent: [{name, person_id, ts, place, match, frame_id}], threshold, greet}`. `photo_ids`: frame ids of the reference faces |
| `POST /api/people/introduce` `{name}` | Capture the face in view and store it under `name`. `{ok, person, captured, wanted}`; call again for more angles. When nothing was stored: 409 with `why` (no face, that angle already, looks like someone else) and the same `captured`, `wanted` |
| `POST /api/people/{id}/name` `{name}` | Name a stranger or rename someone. `{ok, person}` |
| `POST /api/people/{id}/forget` | Deletes photos and match data |

### Missions
| | |
|---|---|
| `GET /api/missions` | `{running: [{name, since, status, params}], available: [{name, title, about, new: bool, params: {…defaults}}], routes: [{name, saved}], last_run: {name, ts, distance_m, seconds, trail: [[x, y]], notes: [{n, x, y, ts, place, text}]} \| null}` |
| `POST /api/missions/{name}/start` `{…params}` | follow `{person, distance_m}` · patrol `{route}` · look_around `{frames}` · sentry `{after_min, send_to}` · detective `{route}` · hide_and_seek `{count}` |
| `POST /api/missions/{name}/stop` | |
| `POST /api/routes/record` `{name}` | Save the path just driven as a route on the robot. `{ok, …}` as the robot reports it; 409 with `why` when nothing was driven since the last save |

A mission that won't start answers 409 with the mission's own `why` (Stop is on, no such
person, no saved route…). `last_run.notes` entries also carry `frame_id`, and `last_run` carries
`route`.

### Lab and Setup
| | |
|---|---|
| `GET /api/lab` | `{eyes: {camera_age_ms, change_check_ms, caption_ms, skipped_pct, search_ms, looks, background_looks, skipped}, sensors (Sensors), scorecard: {driving, conversation, memory, speech} each `{score, of, when}` or null}`. Any `eyes` number is null until it has been measured; the scorecard is null until the evals have run |
| `POST /api/evals/run` | Start the evals in the background; progress arrives as `notice`. 404 with `why` while the evals don't exist, 409 while they run |
| `GET /api/settings` / `POST /api/settings` `{…partial}` | Every setting: `{voice, volume, wake_word, persona, top_speed, stop_distance, agency, gear, greet, face_threshold, turn_sign, roll_sign, turn_checked, camera, robot, ros_master_uri, ros_ip, vad_threshold, end_pause_s, follow_up_s}`; `voices`: list for the picker. `turn_sign` and `roll_sign` are 1 or -1. POST answers the same plus `changed`: the names it changed (bad values are skipped, not errors). `robot`, `camera` and the ROS addresses apply on the next start |
| `GET /api/setup` | `{computer: [check], robot: [check], ready: bool}` with check = `{key, title, state: ready \| attention \| waiting, detail, reading, actions: [{id, label}]}` |
| `POST /api/setup/{action}` | `retry` · `reconnect` · `speaker_test` (409 when no browser is playing his voice) · `turn_check` (he turns 30° left as you; answers when he has stopped with MoveResult, `mode` one of firmware, vio, imu, timed on the Scout or sim) · `turn_answer` `{went: "left" \| "right"}` (right flips `turn_sign` and `roll_sign`; either way `turn_checked` becomes true; answers `{ok, turn_sign, roll_sign, turn_checked}`) |
| `POST /api/sim/{action}` | Simulator only (404 otherwise): `obstacle` `{ahead_m}` · `clear` (removes placed obstacles) · `drain` `{to_pct}` · `drop_link` `{seconds}` · `room` `{name}` · `person` `{name, x, y}` in world metres, or `{name, remove: true}` · `reset` |

### Access
| | |
|---|---|
| `POST /api/pair/start` | From this computer only, with the app started with `--lan` (409 otherwise). `{code, address, expires}`. One code at a time, for five minutes, and it works once |
| `POST /api/pair` `{code}` | From the phone. Sets the cookie. `{ok}`; 403 with `why` for a wrong or expired code. Five wrong codes withdraw the open one |
| `GET /api/pair/devices` / `POST /api/pair/devices/{id}/forget` | From this computer only. `[{id, name, paired_at, last_seen}]` |

For microphone input on a phone, start the server with `--lan --certfile CERT --keyfile KEY`.
The certificate must cover the advertised LAN address and be trusted on the phone.
Open Setup over HTTPS. Pairing then returns an HTTPS address and sets a Secure cookie.

Requests from this computer are always allowed. Without `--lan` nothing else can reach the app.
With `--lan`, anything else needs the pairing cookie: without it every `/api`, `/robot` and
socket request is refused with 401 (sockets close with code 4401), except `POST /api/pair`; the
page's own files always load. Every request and both sockets are also refused (403, sockets
4403) when the page's `Origin` is not this server or the `Host` is not one of this computer's
own names or addresses, so another website open in the same browser cannot drive him.
