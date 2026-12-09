# Tactile playground: Rev2 and Rev3

After bringing up the matching hand, launch the force controller and tactile RViz
markers together. Select the revision and hand side explicitly, for example:

```bash
ros2 launch robotis_hand_playground tactile_force_controller_launch.py model:=hx5_d20_rev3 hand_side:=right
```

Use `model:=hx5_d20_rev2` for Rev2 or `hand_side:=left` for a left hand. The
revision selects the RViz tactile geometry: nine cells in a 3×3 layout for Rev2,
or ten cells in a 2–3–3–2 layout for Rev3. The force controller accepts either
channel count from the incoming tactile messages. Other controller settings
remain in `robotis_hand_playground/config/param.yaml`. With no launch arguments,
the revision defaults to Rev2 and the hand side comes from that YAML file.

The optional Matplotlib display uses the same model and hand-side parameters:

```bash
ros2 run robotis_hand_playground matplot_visualize_tactile.py --ros-args -p model:=hx5_d20_rev3 -p hand_side:=right
```
