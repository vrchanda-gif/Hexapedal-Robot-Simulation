# Hexapod Two-Joint Complete Force Package

This is the complete package for the two-joint hexapod tripod-gait simulation and analysis.

## Main goal

This package lets you:

1. Run the MuJoCo simulation interactively.
2. Observe the two-joint alternating tripod gait.
3. Save simulation data to `hexapod_results.csv`.
4. Generate all major plots.
5. Generate the final four force graphs:
   - `F_X(t)` forward force
   - `F_Y(t)` vertical support force
   - `F_Z(t)` lateral force
   - `F_egg(t)` equivalent inertial force on the egg

## Files

### Simulation files

- `hexapod_two_joint_experiment.xml`  
  The MuJoCo robot model with separated two-joint legs.

- `run_two_joint_experiment.py`  
  Runs the simulation and logs data.

- `run_complete_experiment.py`  
  Runs the simulation and automatically generates the main analysis plots.

### Analysis files

- `analyze_two_joint_results.py`  
  Original general plotting script.

- `final_four_force_graphs.py`  
  Final clean force-graph script for:
  `F_X(t)`, `F_Y(t)`, `F_Z(t)`, and `F_egg(t)`.

### Setup files

- `requirements.txt`
- `README.md`
- `README_COMPLETE_EXPERIMENT.md`
- `README_final_four_force_graphs.txt`

## Coordinate convention for presentation

We are using:

```text
X = forward
Y = vertical/up
Z = lateral/side-to-side
```

MuJoCo internally logs:

```text
MuJoCo x = presentation X
MuJoCo z = presentation Y
MuJoCo y = presentation Z
```

So the force equations use:

```text
X = torso_x
Y = torso_z
Z = torso_y
```

## Leg numbering

```text
Leg 1 = LF = left front   = Tripod A
Leg 2 = RF = right front  = Tripod B
Leg 3 = RM = right middle = Tripod A
Leg 4 = LM = left middle  = Tripod B
Leg 5 = LR = left rear    = Tripod A
Leg 6 = RR = right rear   = Tripod B
```

Tripod groups:

```text
Tripod A = {1, 3, 5}
Tripod B = {2, 4, 6}
```

## Recommended workflow

### Step 1: Install requirements

Open PowerShell in this folder and run:

```powershell
python -m pip install -r requirements.txt
```

### Step 2: Run the simulation interactively

```powershell
python run_two_joint_experiment.py --duration 10 --output hexapod_results.csv
```

This opens the MuJoCo viewer and saves the data to:

```text
hexapod_results.csv
```

### Step 3: Generate the final four force graphs

```powershell
python final_four_force_graphs.py
```

This creates:

```text
final_force_graphs/01_FX_forward_force.png
final_force_graphs/02_FY_vertical_support_force.png
final_force_graphs/03_FZ_lateral_force.png
final_force_graphs/04_Fegg_equivalent_force.png
final_force_graphs/05_combined_four_force_graphs.png
```

### Optional: Run everything at once

```powershell
python run_complete_experiment.py --duration 10
```

This runs the simulation and generates the broader analysis plots in:

```text
complete_plots
```

Then you can still run:

```powershell
python final_four_force_graphs.py
```

to generate the final force-specific plots.

## Final four force equations

The final force graphs use:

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

## Important note on the egg

`F_egg(t)` is an equivalent inertial force based on the simulated egg acceleration. It is useful as a payload-shock metric. It should not be treated as a perfect universal egg-breaking criterion because real egg fracture also depends on shell orientation, contact geometry, deformation, padding, impulse duration, and shell variability.
