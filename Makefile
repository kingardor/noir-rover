.PHONY: setup sync models run run-scout test test-live test-ros evals build-bridge sync-bridge doctor keyboard pad

# Everything the simulator needs: the environment, the small model files, the two Ollama models
setup: sync models
	ollama pull lfm3-omni
	ollama pull embeddinggemma-2:440m-nvfp4-text-vision

MAMBA := /opt/homebrew/opt/micromamba/bin/micromamba

# The app's environment (uv)
sync:
	uv sync

# The small model files that are not in git: voice detection and the two face models (about 40 MB)
models:
	uv run python scripts/fetch_models.py --no-ollama
	uv run python scripts/fetch_face_models.py

# Run Noir with the simulator; open http://localhost:8012
run:
	uv run python -m src.server

# Run Noir with the real Scout (starts the bridge in ros_env itself)
run-scout:
	uv run python -m src.server --robot scout

# Offline tests: no model, no ROS
test:
	uv run pytest -q

# Tests that need Ollama with the models pulled
test-live:
	uv run pytest -m live -q

# Tests that need ros_env, a built catkin_ws and a local ROS master (roscore)
test-ros:
	uv run pytest -m ros tests/bridge -q

# Scenario evals against the real model and the simulator
evals:
	uv run python -m evals

# The bridge's packages inside ros_env
sync-bridge:
	$(MAMBA) run -n ros_env pip install -r ros-noetic/requirements.txt

# Build the Scout's message types (roller_eye) into catkin_ws/
build-bridge: sync-bridge
	mkdir -p catkin_ws/src
	rm -rf catkin_ws/src/roller_eye
	cp -r ros-noetic/roller_eye catkin_ws/src/
	$(MAMBA) run -n ros_env catkin_make -C catkin_ws -DCMAKE_POLICY_VERSION_MINIMUM=3.5

# Check both environments and the robot link
doctor:
	bash scripts/doctor.sh

# Drive from the keyboard (posts to the app on :8012)
keyboard:
	uv run python scripts/keyboard_drive_native.py

# Drive with a DualSense or Xbox pad (posts to the app on :8012)
pad:
	uv run --extra pad python controllers/driver.py
