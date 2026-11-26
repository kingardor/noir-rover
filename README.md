# Noir Rover

<p align="center"><img src="docs/img/noir-rover.jpg" alt="Noir, a palm-sized black Moorebot Scout rover, held in one hand in front of a laptop and game controller" width="420"></p>

**A local AI agent that drives a Moorebot Scout rover, on a Mac, with one small model.**
[Liquid's lfm3-omni](https://ollama.com/library/lfm3-omni) through Ollama is Noir's ears, eyes,
brain and voice. A small embedding model searches his memory and a small face model recognises
people. He drives when you ask, looks when you ask what he sees, remembers what he found and
where, keeps a diary with links to camera frames, follows you and patrols. Model inference and
storage run on the Mac.

No robot on hand? The simulator is the default: the same model and the same app, driving a
rover around two drawn rooms.

> **Status.** This is version 2, a rebuild. It was written without the robot: the app has run
> against the simulator, and the ROS bridge against a local ROS master with a stand-in Scout.
> It has not yet driven the real one. [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md) is the checklist
> for the first time it does.

<p align="center"><img src="docs/img/drive.jpg" alt="Drive: the rover's camera fills the window, with speed, heading and range along the top, the conversation with Noir on the right, the drive keys and gears bottom left, and a red Stop button bottom right" width="900"></p>

| Case file | Casebook |
|---|---|
| ![Case file: what he has seen as a board of photos joined by links such as "behind" and "seen with", a list on the left and one thing's details on the right](docs/img/casefile.jpg) | ![Casebook: tonight's diary entry in his words, numbered links to the frames each sentence came from, the day's numbers and a timeline](docs/img/casebook.jpg) |

| Missions | People |
|---|---|
| ![Missions: cards for Follow, Patrol, Look around, Sentry, Detective and Hide and seek, and a map of the last patrol with numbered notes](docs/img/missions.jpg) | ![People: who he knows with match scores, recent sightings, and the steps to introduce someone](docs/img/people.jpg) |

| Lab | Phone |
|---|---|
| ![Lab: where the last turn's time went, each model call's raw output, what he saw, sensors, the eval scorecard and settings](docs/img/lab.jpg) | <img src="docs/img/phone-drive.jpg" alt="Phone, held sideways: the camera full screen with a stick under each thumb and Stop top right" width="420"> |

| Setup | Casebook on a phone |
|---|---|
| ![Setup showing this computer’s model and voice checks, the simulated robot link and driving limits](docs/img/setup.jpg) | ![Casebook diary and timeline in the portrait phone layout](docs/img/phone-casebook.jpg) |

## What he does

| | |
|---|---|
| **Drive** | Keyboard (WASD, Q and E to turn), a DualSense or Xbox pad, or two thumb sticks on a phone. Three gears: fine, cruise, boost. Let go and he stops |
| **Talk** | Say "Noir…" or type. "Drive forward half a metre", "turn left ninety degrees", "what do you see?", "have you seen my keys?", "follow me", "go home" |
| **See** | Ask about the current camera frame. Background checks skip frames that look like the previous scene |
| **Remember** | Things, people and events, with where and when, the frames they came from, and how things sit relative to each other. Ask the Case file in plain words |
| **Keep a diary** | Writes a daily entry from the event log. Open a numbered citation to inspect the camera frame when one is available |
| **Missions** | Follow a person, patrol a saved route, look around. Go home currently works in the simulator. New: Sentry (keeps watch when nobody he knows is around), Detective (a patrol narrated aloud and written up), Hide and seek |
| **Know people** | Introduce someone in five captures; he greets people he knows when they come back |
| **Stop** | Space, Esc, the red button, or saying "stop". Stop latches: nothing drives, including Noir, until you hold to release. Letting go of the keys or sticks stops him too |

## Run it

On a Mac with Apple Silicon, [uv](https://docs.astral.sh/uv/) and [Ollama](https://ollama.com):

```bash
make setup     # the Python environment, the small model files, the two Ollama models
make run       # the simulator; open http://localhost:8012
```

`make setup` pulls `lfm3-omni` (2.4 GB) and `embeddinggemma-2:440m-nvfp4-text-vision` (0.7 GB)
through Ollama, and downloads the voice-detection and face models (about 40 MB) into `models/`.

- **Gamepad:** `make pad` (DualSense or Xbox, over Bluetooth, macOS).
- **Phone:** `uv run python -m src.server --lan`, then Setup → Pair a phone and type the code on
  the phone. Hold the phone sideways to drive or upright to chat. Drive and typed chat work over HTTP.
  For the phone microphone, serve HTTPS with a certificate the phone trusts and that covers
  the Mac’s LAN address. Add `--certfile /path/to/cert.pem` and `--keyfile /path/to/key.pem`
  to the LAN command, open Setup over HTTPS on the Mac, then pair using the HTTPS address shown.
- **Trying things in the simulator:** the Lab can place an obstacle, drain the battery, drop
  the link or move him to the other room.

### With the real Scout

ROS lives in exactly one small program, the bridge, in its own environment. Everything else
runs without ROS.

```bash
brew install micromamba
micromamba create -n ros_env -c conda-forge -c robostack-staging ros-noetic-ros-base python=3.11 --yes
make build-bridge                               # builds the Scout's message types into catkin_ws/
echo "10.42.0.1 linaro-alip" | sudo tee -a /etc/hosts
make doctor                                     # checks both environments and the robot link
make run-scout                                  # the app starts and watches the bridge itself
```

Set `ros_ip` to this Mac's address on the robot's network (`ifconfig | grep 10.42.`), in Setup
or `settings.json`. Then work through [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md): which way is
left, whether he stops when commands stop, and the rest of what only the real robot can answer.

## How it works

```
Browser: the Cockpit (web/, static files, no build step)
   │  /ws/video  JPEG frames, newest only      /ws/events  state, steps of a turn, memory
   ▼
The app (src/): plain Python through uv. No ROS needed to run it.        Ollama
   server · core · agent · motion · eyes · memory · faces · missions       lfm3-omni
   robot/sim (the default body) · robot/scout (talks to the bridge)        embeddinggemma
   │  this computer only: one socket (commands in, frames and sensors out)
   ▼
The bridge (ros-noetic/): the only ROS program, in ros_env
   scoutros.py (unchanged from the build that drove the robot) + bridge.py
   │  ROS
   ▼
Scout: /cmd_vel · /CoreNode/jpg · /SensorNode/* · /UtilNode/algo_* · /NavPathNode/*
```

**A turn.** Noir plans a request in parallel: one call plans the wheels,
one picks a skill (follow, patrol, look…), one picks tools (recall, the clock, who is in view),
one picks a mood. The moves and tools run. Then one more call writes the spoken line, seeing
only what actually happened. Before he says it, the line goes through checks: numbers, names
and sightings must come from a tool result, the camera, memory or your own words; he must own
what he did and not claim what he didn't. A line that fails is rewritten once, then replaced by
a plain statement of the result. "Stop" never waits for a model.

**Motion.** The arbiter handles wheel velocities and precise moves. Saved patrol routes run
inside the Scout firmware. Noir starts and cancels those routes through the bridge. The
following speed and obstacle limits apply to the wheel commands Noir sends directly.

1. Priority is Stop, then you, then Noir, then a mission. Any key or stick takes the wheel from
   Noir at once.
2. Stop latches until you release it, and ends follow, missions and patrol.
3. Forward is blocked with something closer than the stop distance (0.30 m by default). No
   reading is shown as unknown, not as clear.
4. Every command, from every source, is limited to 1.5 m/s and the wheel budget the motor
   node can take.
5. A drive command lives 0.4 s unless renewed. Precise moves run in steps of at most 0.3 m with
   Stop checked between steps.
6. "Noir may drive on his own" is a setting: never, ask first (the default), or within limits.
7. The bridge repeats the limit checks, sends exactly one zero when a held command ends, and
   one more whenever the wheels reconnect to it, in case an earlier bridge died mid-command.

**Memory** is one SQLite file: things, people, events, sightings with place and pose, links
between things, and the diary. Frames are saved only when something new is stored. Search uses
text and image embeddings. The simulator keeps its own memory file, so it never mixes with the
robot's.

**Standing in for the robot.** Three layers: the simulator (a 2-D world with walls, a dock,
odometry, a ray-cast range sensor, battery drain and a drawn camera view), a fake bridge in
the tests that speaks the bridge's exact wire format, and a fake `rospy` with a Scout that
misbehaves the way the real one did (a motor node that drops its subscription, a camera whose
type appears late, a precise turn that returns -1). On top of that, `scripts/fake_scout_node.py`
runs as real ROS nodes against a local `roscore`, so the real bridge can be driven end to end
without the robot.

## Testing

| Command | What it exercises |
|---|---|
| `make test` | Offline tests for the arbiter, simulator, planners, memory, missions, controller transport, server and browser UI |
| `make test-live` | Local Ollama models on recorded audio, drawn images, scripted robot responses and memory queries |
| `make test-ros` | A local ROS master, the real bridge and a stand-in Scout handling motion, sensor readings and reconnects |
| `make evals` | Three trials per behavior scenario, synthetic speech clips, and a separate model grading the transcripts |

On November 26, 2026, all **883 offline tests**, **18 live-model tests** and **4 ROS integration
tests** passed on the Mac. The simulator benchmark passed **486 of 555 behavior trials** and **323 of 343
synthetic speech checks**. Driving passed 155/165, missions 97/105, conversation 128/168,
memory 64/69 and vision 42/48. The [evaluation report](evals/RESULTS.md) records the tested
revision, reply grades, misses and separate reruns after fixes.

The evaluation writes the per-category scores and transcripts under `evals/results/`.
The Lab reads the full run from `latest.json`. If a run is interrupted, its startup message
gives the SQLite checkpoint path to pass to `uv run python -m evals --resume`. The optional grading pass uses
`qwen3.5:35b-a3b-nvfp4`. Pass `--no-judge` to `uv run python -m evals` to run just the
behavior and speech checks. The speech suite uses generated voices. Microphone performance
with someone talking in a room, stop distance on the floor and recognition from the Scout’s
camera still need hardware measurements.

In a separate Chrome check, a recorded voice asked “What do you see in front of you?” through
the Cockpit microphone. Noir inspected the current simulator frame and replied aloud, “A mug
is in front of me.” The turn took 4.15 seconds. A simulated patrol covered 13.67 m and recorded
six observations. The four-paragraph Casebook entry included twelve camera-frame references.

## Layout

| Path | What lives there |
|---|---|
| `src/contracts.py` | Every cross-module interface, the units and the limits |
| `src/robot/` | `sim.py` (the simulator) and `scout.py` (talks to the bridge and keeps it running) |
| `src/motion.py` | The arbiter: the only thing allowed to move the wheels |
| `src/brain.py`, `agent.py`, `core.py`, `tools.py` | The model client, the planners and checks, the turn, the tools |
| `src/audio/` | Voice detection, wake word, transcription, his voice |
| `src/eyes.py`, `memory.py`, `faces.py`, `diary.py` | Looking, remembering, recognising people, the Casebook |
| `src/missions.py` | Follow, patrol, look around, go home, sentry, detective, hide and seek |
| `src/server.py` | FastAPI: the sockets and `/api` ([docs/API.md](docs/API.md)) |
| `ros-noetic/` | `scoutros.py` (frozen), `bridge.py`, the Scout's message definitions |
| `controllers/driver.py` | DualSense / Xbox pad through macOS GameController |
| `web/` | The Cockpit. No build step; fonts and icons are local |
| `tests/`, `evals/` | Offline tests with stand-ins for the robot; evals with the real model |

## Safety and privacy

- Everything runs on this computer. No cloud model, no telemetry, no CDN.
- The app listens on this computer only. With `--lan`, a phone needs a one-time pairing code,
  and requests from other websites open in the same browser are refused.
- Faces stay in `data/` on this computer. Forget deletes the photos and the match data.
- Until the checks in [docs/ROBOT_DAY.md](docs/ROBOT_DAY.md) are done on the real robot, treat
  every safety rule above as proven on the simulator and the stand-in Scout only.

## Licence

GPL-3.0. See [LICENSE](LICENSE). The bundled Barlow and JetBrains Mono fonts use the SIL
Open Font License. Phosphor icons use the MIT License. Their notices are in `web/` and `web/fonts/`.
