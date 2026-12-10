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

## Optional TP1 slowdown envelope

In the kinematic simulator, edit a restricted zone and tick **Enable
slowdown**. **Thickness** adds a blue band outside the zone, and **Speed
limit** caps the tool center point's linear speed there. The inner zone
still rejects crossing moves. **Preview zone** shows the draft; it does not change
motion. Save the settings and activate the zone to enforce them.

Try a wall envelope of **10 cm** at **5 cm/s**. Run a move that passes
near the wall without entering it and watch **Measured speed** and **Envelope limit**.
Then try a move that crosses the same wall. When slowdown envelopes
overlap, the lowest limit applies. This is a simulator exercise, not a
whole-arm or physical-robot safety feature.

Joint actions coordinate the seven axes and ramp up and down together.
Cartesian pose actions follow a straight tool path and interpolate orientation.
A pose can be refused if the intervening path is unreachable even when the
endpoint is reachable by a joint move. Sequences settle at each action before
grasp, release or delay. The speed slider is a percentage of the available
joint speed; its **Estimated maximum** is not a commanded tool speed.
The workspace reports tool coordinates in metres, pose actions use millimetres,
and gripper targets show both the closure and the complementary opening.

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
