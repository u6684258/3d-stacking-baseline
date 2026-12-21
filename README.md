# 3D stacking with stability reasoning

[Read *Stable and Robust: Stacking Objects using Stability Reasoning* (PDF)](3dstacking.pdf)

How can a robot arrange several objects on a tray so they stay put when the tray tilts? This C++ planner searches for an order and pose for each object. It checks the geometry of candidate placements and uses CGAL to solve for contact forces. The ROS evaluator tests the resulting stack in Gazebo.

This repository archives the **2018 research baseline** from `3d-stacking-master`, credited to **fantastdd**. It contains the planner used by the archived evaluator. It does not include the later COMP2560 extensions or establish which revision produced the paper’s tables.

## Follow a stacking run

1. [The evaluator](src/eval/src/eval.cpp) loads a scene, spawns its SDF models in Gazebo and starts the planner.
2. [The planner wrapper](3d-lib-test/RunPlannerAlgo.cpp) passes the objects, ground normal, table position and tilt angle to [StackingPlanner5.cpp](3d-lib-test/NewStacker/StackingPlanner5.cpp). Start with `place_next_block` to follow the search.
3. [Contact geometry](3d-lib-test/globstan/ContactInfo2.cpp) and [global stability checks](3d-lib-test/globstan/globstanS2.cpp) supply the physical constraints. The evaluator takes the best placement sequence back into simulation.

## Working with the archive

The original Linux setup used ROS 1 with catkin, Gazebo 5 or 7 with `gazebo_ros`, CGAL Core, Eigen, Boost and Geomview. The following commands outline the intended workflow from the repository root after sourcing ROS. This legacy build has not been verified.

```bash
catkin_init_workspace src
catkin_make
source devel/setup.bash
roslaunch sim_env test_world.launch
```

In a second terminal, source ROS and run the evaluator from the same workspace once you have compatible scenes.

```bash
source devel/setup.bash
rosrun eval eval 0.4 /absolute/path/to/experiments/
```

The first argument is the tilt angle. The second points to a directory containing one subdirectory per scene. Each scene needs a `scene_c` description for [SceneReader](3d-lib-test/SceneReader.h) and matching `.sdf` models for Gazebo.

### Reproduction limits

- The original scene set is missing. The [generator scripts](exp_generator/) are incomplete because `gen_random_block` and `estimate_hardness` were absent from the archive.
- The wrapper sets a 10-second CPU time budget. The paper reports a five-minute limit per instance. Treat the archived defaults as development settings.
- The archive keeps the ROS evaluation path and omits compiled programs, backups, unrelated projects and obsolete test targets. Machine-specific build and launch paths were replaced with relative or ROS package paths.

## Attribution

The original source carries a 2016 copyright notice for fantastdd. See the preserved [BSD 3-Clause license](LICENSE) for redistribution terms. The paper is included separately and remains subject to its authors’ rights.
