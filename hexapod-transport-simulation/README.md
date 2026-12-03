# Ant-Inspired Hexapedal Robot for Fragile Payload Transport on Inclined Terrain

Vishal Chandar · University of California, Santa Cruz

A six-legged MuJoCo robot carries an egg-like payload using an alternating tripod gait. Each leg has a lift joint and a swing joint. The two experiments run the controller on level ground and on a 20° incline.

[Read the final paper](paper/Chandar-final-paper.pdf). The paper includes a link to the simulation video on its references page.

## Run the paper experiments

Open a terminal in this folder and run the commands below. Each simulation lasts 30 seconds of simulated time. Remove `--no-viewer` to watch the gait.

```bash
python -m pip install -r requirements.txt
python run_two_joint_experiment.py --duration 30 --no-viewer
python final_four_force_graphs.py
python zoom_startup_force_graphs.py
python run_two_joint_experiment_slope20.py --duration 30 --no-viewer
python final_four_force_graphs_slope20.py
```

| Paper figure | Generated combined plot |
| --- | --- |
| 3 · Flat ground | `final_force_graphs/05_combined_four_force_graphs.png` |
| 4 · Flat-ground startup | `zoom_startup_force_graphs/05_combined_zoom_startup.png` |
| 5 · 20° incline | See the combined PNG in `final_force_graphs_slope20/` |

Figure 4's flat-ground plotting script was reconstructed from the archived incline startup script. It uses 0.75–3.25 s as printed on the original graph. The prose and caption round the endpoint to 3 s.

Each run writes a CSV of motion, contact and payload data. The force plots label X as forward, Y as vertical and Z as lateral. The egg force is an equivalent inertial load calculated from acceleration. Original figures are preserved in the PDF. To generate a corresponding startup view for the incline, run `python zoom_startup_force_graphs_slope20.py` after the incline experiment.
