# CLR Connector Mating Demo

A peg-in-hole demo for CLR built on PyTrees behavior trees (`imetro_behavior`), RoboPlan motion planning, and compliant insertion with the stock ros2_controllers admittance controller pair the CLR stack already loads.

The simulated scene adds a connector receptacle with an AprilTag next to the express rack.
A chamfered cylindrical peg is held in the CLR gripper.
The `peg_tip` frame at the end of the peg is the planning and control tip link.

## Running

Start the simulation.

```bash
ros2 launch clr_connector_mating_demo clr_connector_demo_mujoco.launch.py
```

Launch the RoboPlan planning server (planning for `peg_tip`) and the behavior executor:

```bash
ros2 launch clr_connector_mating_demo clr_connector_mating_demo.launch.xml
```

(Optional) Visualize with RViz using the `clr_roboplan_demos` config, and bring up the PyTrees viewer:

```bash
rviz2 -d $(ros2 pkg prefix --share clr_roboplan_demos)/config/clr_roboplan_config.rviz
py-trees-tree-viewer
```

Then run the demo tree:

```bash
ros2 action send_goal /execute_behavior imetro_behavior_msgs/action/ExecuteBehavior '{tree_file_name: connector_mate}'
```

## Automated insertion tests

The `connector_mate_trial` tree runs the connector mating tree once and records it to a rosbag.
The `imetro_behavior_testing` trial runner runs it once per trial of a test file, varying the speed and offset of the insertion.

Start the simulation as above, and launch the demo with a dormant rosbag recorder, which the tree controls through its services.

```bash
ros2 launch clr_connector_mating_demo clr_connector_mating_demo.launch.xml record_rosbags:=true
```

Then run the tests, passing the test file to the trial runner:

```bash
ros2 run imetro_behavior_testing run_behavior_trials.py \
  $(ros2 pkg prefix --share clr_connector_mating_demo)/config/insertion_tests/insertion_smoke_test.yaml
```

Test files are in `config/insertion_tests`.
`insertion_smoke_test.yaml` is a quick two-trial check.
`insertion_offsets.yaml` varies one offset at a time, out to where the insertion fails, and `insertion_lateral_x_tilt_z.yaml` runs every combination of an x offset and a tilt about z.
Each test file sets the `insertion_speed`, `translation_xyz`, and `rotation_xyz_deg` parameters of the tree for each trial, and maps the tree's `params_file`, `results_file`, and `bag_path` ports to the files of each trial.
Write the parameter values as floats, such as `0.0` rather than `0`, since the tree's ports expect floats.

Results go in a new timestamped folder inside `test_results`, relative to the folder you ran the trial runner from, or in the folder you pass with `--output-dir`.
It has a copy of the test file, and a folder for each trial containing:

* `params.yaml`: the parameters of the trial, which the tree reads.
* `results.yaml`: the results the tree writes, which are `tree_completed` and `insertion_depth`.
  The depth is `null` if the trial failed before measuring it.
* `bag`: the rosbag.
* `trial.yaml`: a summary written at the end of the trial, with its parameters, results, and the `status` of the tree.
  A trial folder without one did not finish.

If an insertion fails, the tree pulls the peg back out, so that the next trial can run.
If that fails as well, the arm is stuck, so the tree fails and the trial runner ends the test run instead of recording more failed trials.
Press Ctrl-C to stop the trial runner early, which also cancels the running trial.

To plot the results, pass one or more of the timestamped folders to the plotting script:

```bash
python3 src/clr_demos/clr_connector_mating_demo/scripts/plot_insertion_tests.py test_results/<timestamp>
```

This shows how deep the peg got and the peak force for each trial, and saves them in the first folder as `summary.csv` and `summary.png`.
A sweep over two values, such as `insertion_lateral_x_tilt_z.yaml`, is shown as a heatmap in `summary_grid.png` instead.
Depth in the plots is relative to the true receptacle pose, while `insertion_depth` in `results.yaml` is relative to the AprilTag detection, so the two can differ by a few millimeters.
