# Final Four Force Graphs

Place `final_four_force_graphs.py` in the same folder as your `hexapod_results.csv`.

Run:

```powershell
python final_four_force_graphs.py
```

It creates a folder called:

```text
final_force_graphs
```

with exactly the requested force plots:

```text
01_FX_forward_force.png
02_FY_vertical_support_force.png
03_FZ_lateral_force.png
04_Fegg_equivalent_force.png
```

It also creates:

```text
05_combined_four_force_graphs.png
final_force_graph_values.csv
```

## Coordinate convention

Presentation convention:

```text
X = forward
Y = vertical/up
Z = lateral/side-to-side
```

MuJoCo mapping:

```text
X = torso_x
Y = torso_z
Z = torso_y
```

## Force equations

```text
F_X(t) = M * a_X(t)
F_Y(t) = M*g + M * a_Y(t)
F_Z(t) = M * a_Z(t)
F_egg(t) = m_egg * |a_egg(t)|
```

with:

```text
M = 1.896 kg
m_egg = 0.060 kg
g = 9.81 m/s^2
```

No egg-breaking threshold line is included in these graphs.
