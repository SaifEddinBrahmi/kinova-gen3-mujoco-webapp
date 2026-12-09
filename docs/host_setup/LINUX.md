# TP1 simulator host setup — Linux

These steps install the **S1 kinematic simulator** on the PC that runs the
server. Only this PC needs Python and the simulator. The student PCs need a
web browser. You do not need ROS 2 or the original robotics workspace.

## 1. Get the simulator and install its dependencies

On the host, you need Git, Python 3 (with `venv`), and access to the private
GitHub repository. If Python or `venv` is missing on a managed PC, ask IT to
install it.

```bash
git clone --branch main https://github.com/SaifEddinBrahmi/kinova-gen3-mujoco-webapp.git
cd kinova-gen3-mujoco-webapp
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

The robot model, meshes, and textures are included in `main`. If Git isn't
available, download and extract the ZIP for `main` while signed in to GitHub,
then open a terminal in the folder containing `run.sh` and start at
`python3 -m venv .venv`.

## 2. Start the first student instance

In the simulator folder, run:

```bash
source .venv/bin/activate
MUJOCO_GL=egl bash ./run.sh --backend kinematic --mode s1 --host 0.0.0.0 --instance student01
```

Keep that terminal open. First, open [http://127.0.0.1:8101/](http://127.0.0.1:8101/)
**on the host** and check that the live 3D robot moves. Then copy the
**Student URL** printed in the terminal and open it on a student PC.
`127.0.0.1` is for the host only; students use the host's network IP.

## 3. Start the other two instances

Open two more terminals in the same folder. In each, run
`source .venv/bin/activate`, then run one of these commands, **one per terminal**:

```bash
MUJOCO_GL=egl bash ./run.sh --backend kinematic --mode s1 --host 0.0.0.0 --instance student02
MUJOCO_GL=egl bash ./run.sh --backend kinematic --mode s1 --host 0.0.0.0 --instance student03
```

`student02` uses port `8102` and `student03` uses `8103`. Give each PC
its own printed URL and leave all three terminals open. Use `Ctrl+C` in a
terminal to stop that instance. Saved actions, sequences, and zones are in
`var/instances/`; back up that folder before replacing the simulator folder.

## If something doesn't work

- **Dependencies are missing:** activate `.venv` in the same terminal before
  running the launcher.
- **The page opens but the robot view is blank:** check the terminal for
  MuJoCo, EGL, or graphics driver errors.
- **It works on the host but not on a student PC:** ask IT to check that the
  classroom network allows the student PCs to reach the Linux host on
  **inbound TCP ports 8101–8103**. Those ports are on the host, not the
  student PCs. Ping is not required. Use only a trusted classroom network;
  do not expose the simulator to the Internet.
