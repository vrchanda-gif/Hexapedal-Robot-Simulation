# 20 Degree Slope Add-On for the Final Hexapod Simulation

These files add a 20 degree uphill slope to the already-working two-joint tripod-gait simulation.

The gait controller is intentionally unchanged:
- same phi/theta joint targets
- same lift/swing/plant/hold timing
- same stance-drive logic
- same friction coefficients
- same robot/leg geometry

Only the terrain and initial robot pose were changed so the robot starts aligned with the slope.

## Files

- hexapod_two_joint_experiment_slope20.xml
  - same robot and gait geometry, but with a 20 degree inclined ground plane.
  - ground uses euler="0 -20 0", making +x uphill.
  - torso starts with euler="0 -20 0" and z=0.361 to avoid initial foot penetration.

- run_two_joint_experiment_slope20.py
  - same gait code as the flat-ground run script.
  - only the MODEL_PATH points to the slope XML.
  - default output is hexapod_results_slope20.csv.

- final_four_force_graphs_slope20.py
  - reads hexapod_results_slope20.csv.
  - outputs full-run force graphs to final_force_graphs_slope20.

- zoom_startup_force_graphs_slope20.py
  - reads hexapod_results_slope20.csv.
  - outputs 0.75 s to 3.25 s zoomed startup graphs to zoom_startup_force_graphs_slope20.

## How to use

Copy these files into the same folder as your existing final simulation package.

Run the slope simulation:

```powershell
python run_two_joint_experiment_slope20.py --duration 30
```

This creates:

```text
hexapod_results_slope20.csv
```

Generate the full-run slope graphs:

```powershell
python final_four_force_graphs_slope20.py
```

Generate the startup-spike zoomed slope graphs:

```powershell
python zoom_startup_force_graphs_slope20.py
```

## Notes for the paper

For robot + payload mass M = 1.896 kg:

- weight: Mg ≈ 18.6 N
- downhill gravitational component on 20 degree slope: Mg sin(20°) ≈ 6.36 N
- normal component: Mg cos(20°) ≈ 17.5 N

This lets you compare the same gait on flat ground versus a more demanding inclined terrain.
