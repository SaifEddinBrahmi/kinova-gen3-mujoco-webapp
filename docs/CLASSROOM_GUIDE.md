# Classroom Guide

## One student instance

Run the kinematic backend on the server PC:

```bash
cd /home/saif/devel
simulation/kinova_webapp/run.sh \
  --backend kinematic \
  --mode s1 \
  --host 0.0.0.0 \
  --instance student01
```

Share the printed `Student URL`. The launcher prefers the server's Wi-Fi
address. Set `KINOVA_SIM_PUBLIC_HOST` before launching if students use a
different network address. The default numbered port is `8101` for
`student01`, `8102` for `student02`, and so on. Each instance has its own state
file under `var/instances/`.

## Mode selection

- `s1`: robot motion, actions, sequences, object pose, gripper, and zones.
- `s2`: all S1 features plus the virtual camera, perception views, and Code Lab.

Use the kinematic backend for parallel students. Keep mc_rtc as a single
instructor or demonstration instance unless separate controller processes are
configured deliberately.

## Submission workflow

Students use **Submit TP** only after the six Code Lab tasks pass, a qualified
vision target is built, the prepared actions are assembled into a sequence,
and the simulated pick-and-place completes. The server writes a submission
record to `TP/submissions/` and the interface displays a confirmation.
