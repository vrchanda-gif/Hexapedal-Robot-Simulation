# Complete Two-Joint Hexapod Experiment

This is the consolidated experiment package.

## What it does

`run_complete_experiment.py` lets you:

1. open and observe the MuJoCo simulation,
2. log the full simulation to `hexapod_results.csv`,
3. generate all major analysis plots automatically.

## Run everything

```powershell
python run_complete_experiment.py --duration 10
```

This opens the viewer, runs the gait, saves the CSV, and creates a folder called:

```text
complete_plots
```

## Run without viewer

```powershell
python run_complete_experiment.py --duration 10 --no-viewer
```

## Analyze an existing CSV only

```powershell
python run_complete_experiment.py --analyze-only
```

## Optional egg acceleration comparison line

Use this only as a selected design threshold, not as a universal egg-breaking threshold:

```powershell
python run_complete_experiment.py --duration 10 --egg-limit-g 10
```

## Convention

Presentation convention:

- X = forward
- Y = vertical/up
- Z = lateral/side-to-side

MuJoCo mapping:

- X = `torso_x`
- Y = `torso_z`
- Z = `torso_y`

Egg acceleration mapping:

- a_X = `egg_ax`
- a_Y = `egg_az`
- a_Z = `egg_ay`

## Important egg note

Egg cracking is not determined by a universal acceleration threshold. It depends on contact force, deformation, orientation, impact duration, shell variability, and energy absorption. The egg acceleration graph should be presented as a payload-shock metric, not as a guaranteed break/no-break classifier.
