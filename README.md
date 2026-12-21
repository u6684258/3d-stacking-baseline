# 3D stacking with stability reasoning

Mingyu Hao’s COMP2560 project builds on the stacking method proposed by [Ge et al. (2017)](#reference). The project explored how to choose placements using the stack’s overall center of mass, limit stack height and assess robustness.

How can a robot arrange several objects on a tray so they stay put when the tray tilts? This C++ planner searches for an order and pose for each object. It checks the geometry of candidate placements and uses CGAL to solve for contact forces. The ROS evaluator tests the resulting stack in Gazebo.

This repository preserves the 2018 C++ baseline and ROS evaluator used as a starting point. The archived files lack the revision history needed to identify which later changes are present.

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

## Reference

Xiaoyu Ge, Jochen Renz, Nichola Abdo, Wolfram Burgard, Christian Dornhege, Matthew Stephenson and Peng Zhang (2017). [*Stable and Robust: Stacking Objects using Stability Reasoning*](3dstacking.pdf). IJCAI 2017 Workshop on Human-Robot Engagement in the Home, Workplace and Public Spaces, Melbourne, Australia.

[Workshop program](https://ijcaihumanrobotengagement.webnode.page/program/) · [Original workshop proceedings (PDF)](https://5f81810e9c.cbaul-cdnwnd.com/fdf458148e131f75b11774eae3812fe6/200000015-13ded14d8c/IJCAI%20Human-Robot%20Engagement%20Workshop%202017%20Proceeding.pdf?ph=5f81810e9c)

## License

See the [BSD 3-Clause license](LICENSE) for the source code’s copyright notice and redistribution terms. The paper remains subject to its authors’ rights.
