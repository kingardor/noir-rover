# CLAUDE.md

Guidance for working in this repository.

## What this is

Noir is a local AI agent that drives a Moorebot Scout rover. One small model (lfm3-omni,
through Ollama) hears, sees, thinks and speaks. An embedding model searches his memory and a
small face model recognises people. Inference and memory storage run locally.

The robot talks ROS. ROS lives in exactly one small program, the bridge. Everything else is
plain Python that runs with no ROS installed, against a simulator by default.

```
Browser (web/, static)  ──/ws/video, /ws/events, /ws/audio, /api/*──►  the app (src/)  ──► Ollama
                                                                          │ local socket + requests
                                                                          ▼
                                                              the bridge (ros-noetic/, in ros_env)
                                                                          │ ROS
                                                                          ▼
                                                                        Scout
```

## Commands

```bash
make setup                   # uv sync, the small model files, the two Ollama models
uv run python -m src.server  # run with the simulator; open http://localhost:8012
make run-scout               # run with the real Scout (the app starts the bridge itself)
make test                    # offline tests (no model, no ROS)
uv run pytest -m live        # tests that need Ollama with the models pulled
uv run pytest -m ros         # tests that need ros_env and a local ROS master
make evals                   # the behaviour evaluation: the real model driving the simulator
make build-bridge            # build the Scout's message types into catkin_ws/ (needs ros_env)
make doctor                  # check both environments
```

## Layout

| Path | What lives there |
|---|---|
| `src/contracts.py` | Every cross-module interface, the units and the limits. Change it first |
| `src/robot/` | `sim.py` (the simulator) and `scout.py` (talks to the bridge and keeps it running) |
| `src/motion.py` | The arbiter: the only thing allowed to move the wheels |
| `src/brain.py`, `agent.py`, `core.py`, `tools.py` | The model client, the planners and guards, the turn, the tools |
| `src/audio/` | Voice detection, wake word, transcription, his voice |
| `src/eyes.py`, `memory.py`, `faces.py` | Looking, remembering (SQLite), recognising people |
| `src/missions.py` | Follow, patrol, look around, sentry, detective, hide and seek |
| `src/server.py` | FastAPI: the sockets and `/api` (contract: `docs/API.md`) |
| `ros-noetic/` | `scoutros.py` (do not edit), `bridge.py`, `roller_eye/` message definitions |
| `controllers/driver.py` | DualSense / Xbox pad through macOS GameController |
| `web/` | The Cockpit UI. No build step, self-hosted fonts and icons |
| `tests/` | One folder per area, plus `tests/fakes/` (a stand-in for `rospy` and the Scout) |
| `evals/` | Scenario evals against the real model and the simulator; results in `evals/results/` |
| `docs/` | `API.md` (browser and app), `ROBOT_DAY.md` (what to check the first time the Scout is on) |

## Rules that are easy to break

- **Units and signs.** Metres, seconds, degrees. `forward` ahead, `right` to his right, `left`
  turns positive. Only `src/robot/scout.py` and `ros-noetic/` may think in raw twist axes.
- **`ros-noetic/scoutros.py` is frozen.** It is the only code that has driven the real robot
  and it cannot be re-tested without one. Build around it.
- **Only the arbiter moves the wheels.** Nothing else calls `robot.twist`, `move_precise` or
  `turn_precise`. Priority: Stop, you, Noir, a mission.
- **Never stream zero commands while idle.** One zero when a hold expires and one when the
  wheels (re)connect to the bridge, then silence. A stream of zeros once broke all other motion
  on the real robot.
- **Memory keeps things, not the room.** Floors, walls, captions and people-as-objects are
  dropped in `memory.normalise_label`; a link between two things must say where ("on", "next to").
- **Nothing raises for an ordinary failure.** Robot off, model slow, nothing found: return a
  result that says so.
- **He only says what he can back up.** Numbers, names and sightings in a spoken line must come
  from a tool result, the scene, memory or the user's own words. The guards enforce it.
- **No decision tables in system prompts.** Planners return a fixed choice from a list.
- **Plain words in the UI.** Sentence case, no jargon, every state an icon plus a word, no
  green, red only for Stop and faults, ice blue only for "Noir is acting" or "selected".
- **Offline first.** No CDNs. Fonts, icons and models are local.

## The values the real robot taught us

Kept from the build that drove the Scout; see `git log` for the stories.

- Hold a drive command 0.4 s, re-published at 30 Hz, one zero on expiry.
- Limits 1.5 m/s linear and 12 turn units; wheel budget `linear/1.5 + turn/12 <= 1`.
- Gears: fine 0.22/3.0, cruise 0.25/4.0, boost 1.4/10.0.
- No fixed XMLRPC port for the ROS node; restarting the bridge is how `/cmd_vel` reconnects.
- The firmware's precise turn is unreliable: try it, then fall back to the gyro turn.
- Follow: 5 Hz, yaw gain 1.6, forward gain 1.4, face height target 20% of the frame.
