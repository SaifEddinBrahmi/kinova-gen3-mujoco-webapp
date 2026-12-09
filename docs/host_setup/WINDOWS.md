# TP1 simulator host setup — Windows

These steps install the **S1 kinematic simulator** on a Windows PC that runs
the server. The student PCs need only a web browser. You do not need ROS 2,
WSL, or the Linux launcher. The full Windows setup has not yet been tested,
so check the live 3D view before class.

## 1. Get the simulator and install its dependencies

Install 64-bit Python 3 with the `py` command, and Git if you will clone
the repository. If this is a managed PC and installation is blocked, ask IT.
In **PowerShell**, run:

```powershell
git clone --branch main https://github.com/SaifEddinBrahmi/kinova-gen3-mujoco-webapp.git
cd kinova-gen3-mujoco-webapp
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

The robot model, meshes, and textures are included in `main`. If Git isn't
available, download and extract the ZIP for `main` while signed in to the
private GitHub repository. Open PowerShell in the extracted folder containing
`requirements.txt` and start at `py -m venv .venv`.

## 2. Start the first student instance

Run the Python server directly from the simulator folder. **Do not set
`MUJOCO_GL=egl`**; that was for the Linux host.

```powershell
.\.venv\Scripts\python.exe .\app\server.py --backend kinematic --mode s1 --host 0.0.0.0 --port 8101 --data .\var\instances\student01.json
```

Keep PowerShell open. On the host, open
[http://127.0.0.1:8101/](http://127.0.0.1:8101/) and check that the live 3D
robot moves. Then open a **second** PowerShell window and run `ipconfig`.
Find the **IPv4 Address** of the adapter the host uses (Wi-Fi or Ethernet).
The first student opens `http://HOST_IP:8101/`, with `HOST_IP` replaced by
that address. The direct Windows command does not print a Student URL.

## 3. Start the other two instances

Open two more PowerShell windows in the simulator folder and run **one
command per window**:

```powershell
.\.venv\Scripts\python.exe .\app\server.py --backend kinematic --mode s1 --host 0.0.0.0 --port 8102 --data .\var\instances\student02.json
.\.venv\Scripts\python.exe .\app\server.py --backend kinematic --mode s1 --host 0.0.0.0 --port 8103 --data .\var\instances\student03.json
```

Give the other two students `http://HOST_IP:8102/` and
`http://HOST_IP:8103/`. Keep the three server windows open. Use `Ctrl+C` to
stop an instance. Saved actions, sequences, and zones are in `var\instances\`;
back up that folder before replacing the simulator folder.

## If something doesn't work

- **`py` is not recognized:** check whether Python and its launcher are
  installed. Ask IT if you cannot install them yourself.
- **The page opens but the robot view is blank:** check PowerShell for MuJoCo
  or OpenGL errors and ask IT to check the graphics driver if needed.
- **It works on the host but not on a student PC:** ask IT to allow the
  classroom PCs to reach the Windows host on **inbound TCP ports 8101–8103**
  and check for Wi-Fi isolation. No ports need to be opened on the student PCs.
  Use only a trusted classroom network; do not expose the simulator to the
  Internet.
