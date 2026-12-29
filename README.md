# Kinova Gen3 Teaching Simulator

Simulate the Kinova Gen3 arm and its gripper in your browser. No physical robot, camera or ROS 2 installation is needed.

## Windows · PowerShell

### 1. Open the project

Open the cloned folder containing `requirements.txt` in File Explorer.
Type `powershell` in the address bar and press **Enter**.

<details>
<summary>Not cloned yet? Run these commands in PowerShell.</summary>

```powershell
git clone https://github.com/SaifEddinBrahmi/kinova-gen3-mujoco-webapp.git
cd .\kinova-gen3-mujoco-webapp
```

</details>

### 2. Install once

Run these commands **one at a time**. The first selects **Python 3.10** even if another version is the default.

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

If the first command fails, stop and run `py --list`. If Python 3.10 is missing, install **Python 3.10 (64-bit)** before trying again.

### 3. Start TP2 with the saved demo

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role instructor
```

Keep PowerShell open and visit **<http://127.0.0.1:8090/>** on the same PC.
This demo uses saved positions, so you can run it before calibration.

1. Click **Object → Activate object**. Keep the default position.
2. Open **Sequences** and click **Execute** next to **TP2 - Vision pick and place (-150 mm Y)**.
3. Watch the robot move the box 15 cm to the right and return Home.

To repeat, click **Object → Restore default** first.
To stop, press **Ctrl+C** in PowerShell. Next time, skip the installation.

## Other Windows sessions

Stop the previous session with **Ctrl+C**, then run **one** command below.

**TP1 · Instructor** — <http://127.0.0.1:8090/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s1 --role instructor
```

Activate the object, then run **Demo - Side pick and place 15 cm right** in **Sequences**.

**TP2 · Student** — <http://127.0.0.1:8101/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role student
```

**TP1 · Student** — <http://127.0.0.1:8101/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s1 --role student
```

Students start with **Home** only. Each TP saves their work separately on this PC.

<details>
<summary>Linux · Bash</summary>

From the folder containing `requirements.txt`, install once:

```bash
python3 -m venv .venv
./.venv/bin/python -m pip install -r requirements.txt
```

Start the TP2 demo and open <http://127.0.0.1:8090/>:

```bash
./.venv/bin/python app/server.py --mode s2 --role instructor
```

Use `--mode s1` for TP1 or `--role student` for the student view at <http://127.0.0.1:8101/>.

</details>

[Installation](docs/INSTALLATION.md) · [Classroom guide](docs/CLASSROOM_GUIDE.md) · [Calibration](docs/CALIBRATION_BROWSER.md)
