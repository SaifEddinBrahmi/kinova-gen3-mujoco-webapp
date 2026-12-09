# Kinova Gen3 Teaching Simulator

Standalone MuJoCo teaching application for the Kinova Gen3 and Robotiq 2F-85.

## Quick start

From the simulator folder (the one containing `run.sh`):

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
./run.sh --mode s1
```

Open `http://127.0.0.1:8090`.

Use `--mode s2` for the vision teaching tasks. Use `--backend mc_rtc` when the
same web interface must drive the isolated mc_rtc QP simulation. The default
kinematic backend uses bundled assets and does not require ROS 2.

## Folder map

- `app/`: Python server, simulator, repository, and mc_rtc gateway.
- `assets/kinova_gen3/`: teaching model, STL meshes, and ChArUco images.
- `frontend/`: browser interface and Code Lab.
- `controller/`: simulation-only mc_rtc controller source and local build.
- `config/`: simulation controller configuration.
- `scripts/`: mc_rtc launcher and MuJoCo view utilities.
- `docs/`: installation, architecture, classroom, and student guides.
- `TP/`: task material and student submission staging area.
- `tests/`: Python tests.

## Useful commands

```bash
simulation/kinova_webapp/run.sh --backend kinematic --mode s1
simulation/kinova_webapp/run.sh --backend kinematic --mode s2
simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2
```

For installation and classroom operation, read
[`docs/INSTALLATION.md`](docs/INSTALLATION.md) and
[`docs/CLASSROOM_GUIDE.md`](docs/CLASSROOM_GUIDE.md).

For the browser exercises, read [`docs/CODE_LAB.md`](docs/CODE_LAB.md).
For the separate simulated ChArUco workflow, read
[`docs/CALIBRATION_BROWSER.md`](docs/CALIBRATION_BROWSER.md).

The `controller/build/`, `controller/install/`, `var/instances/`, and
`TP/submissions/` contents are local runtime data and are not part of the
source distribution.
