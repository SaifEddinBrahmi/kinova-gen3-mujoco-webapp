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

### 3. Choose a session

Go to [TP1: Robot motion](#tp1-robot-motion) or [TP2: Vision](#tp2-vision).
Run **one** command, keep PowerShell open and click the link for your role on the same PC.
Press **Ctrl+C** in PowerShell before switching sessions.

- **Instructor** includes the saved demos.
- **Student** starts with **Home** only. Each TP saves your work separately on this PC.

## TP1: Robot motion

**Instructor** — <http://127.0.0.1:8090/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s1 --role instructor
```

1. Click **Object → Activate object**. Keep the default position.
2. Open **Sequences** and click **Execute** next to **Demo - Side pick and place 15 cm right**.
3. To repeat the demo, click **Object → Restore default** first.

**Student** — <http://127.0.0.1:8101/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s1 --role student
```

## TP2: Vision

**Instructor** — <http://127.0.0.1:8090/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role instructor
```

This demo uses saved positions, so you can run it before calibration.

1. Click **Object → Activate object**. Keep the default position.
2. Open **Sequences** and click **Execute** next to **TP2 - Vision pick and place (-150 mm Y)**.
3. To repeat the demo, click **Object → Restore default** first.

**Student** — <http://127.0.0.1:8101/>

```powershell
.\.venv\Scripts\python.exe .\app\server.py --mode s2 --role student
```

---

<details>
<summary>Linux · Bash</summary>

From the folder containing `requirements.txt`, install once:

```bash
python3 -m venv .venv
./.venv/bin/python -m pip install -r requirements.txt
```

**TP1: Robot motion** — <http://127.0.0.1:8090/>

```bash
./.venv/bin/python app/server.py --mode s1 --role instructor
```

**TP2: Vision** — <http://127.0.0.1:8090/>

```bash
./.venv/bin/python app/server.py --mode s2 --role instructor
```

For either TP, replace `--role instructor` with `--role student` and open <http://127.0.0.1:8101/>.

</details>

[Installation](docs/INSTALLATION.md) · [Classroom guide](docs/CLASSROOM_GUIDE.md) · [Calibration](docs/CALIBRATION_BROWSER.md)
