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

Open `http://127.0.0.1:8101` (student by default).

## Student and instructor sessions

Start either role, or use two terminals to open both on the same PC:

| S2 session | Linux | Windows (PowerShell) | Local address |
|---|---|---|---|
| Student | `./run.sh --mode s2 --role student` | `.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role student` | <http://127.0.0.1:8101/> |
| Instructor | `./run.sh --mode s2 --role instructor` | `.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role instructor` | <http://127.0.0.1:8090/> |

Students start with **Home** and keep their work in `var/instances/tp2.json`
(`tp1.json` in S1). Instructors open `var/state.json` and see **Auto capture**
in S2 kinematic calibration. Demos require that save file on the same PC.
The role applies to everyone using that server address, not to individual
browser tabs. Keep the instructor server local. Named instances (`--instance`)
and explicit Python save paths (`--data`) override the default workspace.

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
