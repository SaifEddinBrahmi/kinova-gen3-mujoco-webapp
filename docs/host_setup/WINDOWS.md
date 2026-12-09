# TP1 simulator host setup — Windows

These steps install the **S1 kinematic simulator** on a Windows PC that runs
the server. The student PCs need only a web browser. You do not need ROS 2,
WSL, or the Linux launcher. The full Windows setup has not yet been tested,
so check the live 3D view before class.

## 1. First-time setup: install Python

If `py -3.12 --version` already prints a version, skip this step. Otherwise,
run the following in **PowerShell** to install the
[official Python Install Manager](https://docs.python.org/3/using/windows.html):

```powershell
Add-AppxPackage -AppInstallerFile https://www.python.org/ftp/python/pymanager/pymanager.appinstaller
```

Close and reopen PowerShell, then install and check Python:

```powershell
py install 3.12
py -3.12 --version
```

Continue once you see `Python 3.12.x`. If the school PC blocks the
installation or asks for an administrator password, stop and ask IT to
install **Python 3.12 (64-bit) with pip**.

## 2. Install and start the simulator

If you received `kinova_webapp-TP1.zip` by USB, copy it to the Windows PC
and extract it. Open the extracted `kinova_webapp` folder in File Explorer
(the one containing `requirements.txt`), then right-click inside it and
choose **Open in Terminal**.

If you're using Git instead, run these commands while signed in with access
to the private repository:

```powershell
git clone --branch main https://github.com/SaifEddinBrahmi/kinova-gen3-mujoco-webapp.git
cd kinova-gen3-mujoco-webapp
```

From the simulator folder, run the three commands below. Installing the
Python packages requires Internet access. The ZIP already includes the
robot assets. **Do not set `MUJOCO_GL=egl`** on Windows.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe .\app\server.py --backend kinematic --mode s1 --host 0.0.0.0 --port 8101 --data .\var\instances\student01.json
```

For later sessions, run only the last command to start the server again.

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

- **`py` is not recognized:** close and reopen PowerShell after installing the
  Python Install Manager. If IT installed Python without the launcher and
  `python --version` shows `Python 3.12.x`, use `python -m venv .venv` instead.
- **The page opens but the robot view is blank:** check PowerShell for MuJoCo
  or OpenGL errors and ask IT to check the graphics driver if needed.
- **It works on the host but not on a student PC:** ask IT to allow the
  classroom PCs to reach the Windows host on **inbound TCP ports 8101–8103**
  and check for Wi-Fi isolation. No ports need to be opened on the student PCs.
  Use only a trusted classroom network; do not expose the simulator to the
  Internet.
