# ARLab movement

Navigation for the robot: mapping, localization on a saved map and driving to entities from the knowledge base, based on Nav2 and SLAM Toolbox.
The architecture is described in the [Building Block View](../../doc/04.%20Building%20Block%20View.md#movement---level-2) and the [Runtime View](../../doc/05.%20Runtime%20View.md) (Scenarios 4, 9, 10 and 11).

## Nodes

| Node | Description |
| --- | --- |
| `movement_orchestrator` | MovementAction server on `/movement/action`. Starts and stops SLAM Toolbox and Nav2, saves maps, runs auto-annotation and drives to entities |
| `movement_local_safety` | Local safety node of the movement module, reports to the central safety node |
| `entity_placer` | Adds entities with a pose clicked in RViz to the knowledge base |

## Launch files

| Launch file | Use |
| --- | --- |
| `mapping_drive.launch.py` | Mapping drive: starts mapping and auto-annotation |
| `task_navigation.launch.py` | Task navigation for testing: starts localization on the saved map and Nav2 |
| `movement_sim.launch.py` | Quick test in the simulation: starts the Ranger sim, mapping and Nav2 |

SLAM Toolbox and Nav2 have their own launch files (`slam_async`, `slam_localization`, `ranger_nav2`), which are only started by the orchestrator.
Parameters are in `params/arlab_navigation_params.yaml`, the simulation overrides in `params/sim_navigation_params.yaml`.

## Simulation

### Quick test

```bash
ros2 launch arlab_movement movement_sim.launch.py
```

Starts the Ranger simulation, the knowledge base, the orchestrator and the entity placer, then mapping and Nav2.

### Mapping drive and task navigation

1. Start the simulation without its own SLAM and Nav2, then the mapping drive:

   ```bash
   ros2 launch manipulator_description manipulator.full.sim.launch.py launch_slam:=false launch_nav2:=false
   ros2 launch arlab_movement mapping_drive.launch.py use_sim:=true
   ```

2. Drive through the sim world, e.g. with `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.
3. Save the map and stop:

   ```bash
   ros2 action send_goal /movement/action arlab_common_interfaces/action/MovementAction "{cmd: map_save}"
   ros2 action send_goal /movement/action arlab_common_interfaces/action/MovementAction "{cmd: stop_all}"
   ```

4. Restart the simulation, so the robot is back at the spawn pose, then start the task navigation:

   ```bash
   ros2 launch arlab_movement task_navigation.launch.py use_sim:=true
   ```

5. Drive to an entity:

   ```bash
   ros2 action send_goal /movement/action arlab_common_interfaces/action/MovementAction "{cmd: move_to_entity, entityid: 154}"
   ```
