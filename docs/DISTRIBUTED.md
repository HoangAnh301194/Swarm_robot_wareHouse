# Distributed warehouse coverage

Run from the repository root on Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic,
Nav2, CycloneDDS and the existing simulation dependencies.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=77
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch mobile2_bot_description coverage_demo.launch.py coordination_mode:=distributed map_profile:=small num_robots:=2 gui:=false rviz:=true
```

Use map_profile:=room for global_map. Use num_robots:=1 through 4.
Omit coordination_mode to retain the centralized demo with its dynamic spawner and docks.
In a second terminal source both setups and match the domain and middleware.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$(ros2 pkg prefix --share mobile2_bot_description)/config/cyclonedds_local.xml"
ros2 node list
ros2 topic info /swarm/rounds -v
ros2 node info /robot1/swarm_agent
```

Expect one swarm_agent per namespace, each using its own navigate_to_pose action.
There is no multi_robot_dispatcher in distributed mode. coverage_grid_server only
feeds RViz and trajectories. Stopping it should leave assignment rounds intact.
Its display can differ from agent estimates because the agents reject pose jumps.
The existing map server, global TF and simulation clock remain shared infrastructure.

## Protocol and limitations

Each agent freezes its map-frame position and compressed brush bitmap once per round.
It repeats its current and previous snapshots on /swarm/rounds (JSON std_msgs/String)
every 0.5 simulated seconds. Session UUID, map and roster digest isolate runs.
Each participant merges bitmaps by OR and computes all bids locally from the
same inputs. Greedy matching sorts entry distance plus 1.5 m per previous assignment,
then robot ID and strip ID. One assignment per robot and strip per round. Horizontal
strips are spaced 20 cm apart. A second phase searches all safe rows for brush
centres that would reach missed cells. Each task has up to three dispatches per phase.
Nav2 drives to the two endpoints. Actual TF samples determine coverage credit.
Adjacent strip filtering reduces conflicts but does not reserve crossing paths.

The roster is fixed. A missing participant blocks new rounds, including after a
permanent failure. In-flight work may finish. Restart the whole launch after a crash.
This version does not implement hot join, peer replacement, automatic docking,
vertical cross-hatching or network partition recovery. Only use on a trusted local
simulation domain. The included DDS profile targets one machine.
STRIPS_FINISHED means no remaining safe brush target, not 100% of all free floor.
PARTIAL indicates exhausted retries or no strips. No connectivity proof is implied.
Keep agents running until all peers report the final round.

## Offline verification

```bash
cd src/mobile2_bot_coverage
python3 -m unittest discover -s test -p test_swarm.py -v
```

The tests use the two real PGM grids, synthetic starts and exact straight endpoint
travel without transit, localization error, obstacles in motion or Nav2.
For 1–4 agents the ideal footprint covered 82.66% of small_map and 87.80% of
global_map. The 30 cm centre margin and roughly 15.8 cm brush radius leave a
wall strip. These figures cannot be compared directly with older Gazebo runs.
ROS runtime validation remains pending. Check that assignments agree across peers,
a disconnected agent stalls the next round, and both robots finish without contact.
