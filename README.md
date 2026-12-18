[![](https://github.com/osrf/traffic_editor/workflows/ci/badge.svg)](https://github.com/osrf/traffic_editor/actions/workflows/ci.yaml)
[![](https://github.com/osrf/traffic_editor/workflows/pycodestyle/badge.svg)](https://github.com/osrf/traffic_editor/actions/workflows/pycodestyle.yaml)

# rmf_traffic\_editor

Welcome!

![](docs/rmf_traffic_editor_gui.png)

This repository has the following directories:
 * `rmf_traffic_editor`: GUI for annotating floorplans to create traffic patterns
 * `rmf_building_map_tools`: Python-based tools to use and manipulate the map files created by `rmf_traffic_editor`, such as:
   * `building_map_server`:  a ROS 2 node to serve maps using `rmf_building_map_msgs`
   * translators to simulators such as Gazebo
   * translators to navigation packages such as `rmf_core` (e.g. `rmf_ros2`)
   * scripts that handle downloading of gazebo models. `pit_crew`, `building_map_model_downloader`...
 * `rmf_traffic_editor_assets`: Gazebo model thumbnails, in used by `traffic_editor` GUI

## Installation

This repository is structured as a collection of ROS 2 packages and can be built using `colcon`.
For full installation of RMF, please refer to [here](https://github.com/open-rmf/rmf).

The `rmf_building_map_tools` package requires the following Python 3 dependencies to generate worlds:

```
sudo apt install python3-shapely python3-yaml python3-requests
```

## Usage

`rmf_traffic_editor` consists of a interface and tools to create a simulation `.world` file from a sketched building floor plan.
These simulation  `.world` file can be used by other applications, not just limited to RMF.

![](docs/building_map_generation.png)

### Traffic Editor GUI

Instructions of `traffic_editor` is located [here](https://osrf.github.io/ros2multirobotbook/traffic-editor.html)

To run traffic_editor GUI, run:
```bash
source install/setup.bash
traffic-editor
```

### Building Map Tools
Once done with the editing of the building map with `traffic_editor`, user can now generate the simulated world file from the saved  `.building.yaml` file (`${building_map_path}`).

**Generate a world file from building map**
```bash
ros2 run rmf_building_map_tools building_map_generator gazebo \
  ${building_map_path} ${output_world_path} ${output_model_dir}
```
_switch arg `gazebo` to `ignition` for generating a world file for ignition_

**Download models used in newly created traffic editor building map.**
```bash
ros2 run rmf_building_map_tools building_map_model_downloader \
  ${building_map_path} -f -e ~/.gazebo/models
```

**Generate Traffic Navigation Path File**
```bash
ros2 run rmf_building_map_tools building_map_generator nav \
  ${building_map_path} ${output_nav_graphs_dir}
```

### MuJoCo patrol demos

The Office and Clinic demos export furnished scenes from the Open-RMF building
maps, then run a full patrol using ROS 2 Jazzy and MuJoCo. They use the selected
map's L1 floor contours, furniture, navigation graph and door names.

**Requirements** are Docker with Linux containers, Bash and internet access.
On Apple Silicon, Docker must support running Linux AMD64 containers for the
pinned Open-RMF dispatcher image. The MuJoCo container builds natively.

From a terminal:

```bash
git clone --branch mujoco-map-generator https://github.com/olej1/rmf_traffic_editor.git
cd rmf_traffic_editor
docker build -t rmf-mujoco-demo:jazzy -f examples/mujoco/Dockerfile examples/mujoco
bash examples/mujoco/run.sh office
bash examples/mujoco/run.sh clinic
```

Run the two demos in sequence. The first run downloads the Docker images
and furniture archives. The scripts get the maps from the pinned Open-RMF
image, download the pinned model archives from Gazebo Fuel, prepare Clinic's
Collada meshes and JPEG textures, export the scene and wait for Open-RMF to
confirm the dispatched task ID as `completed`.

| Demo | Patrol checkpoints in order | Expected scene |
| --- | --- | --- |
| Office | `coe` → `pantry` → `hardware_2` → `lounge` | L1, 79 model instances |
| Clinic | `L1_left_treatment_1` → `L1_left_nurse_center` → `L1_sub_waiting_area_2` | L1, 404 model instances |

Results appear in `mujoco-demo/office/` and `mujoco-demo/clinic/`. Each has
an MJCF scene, its `models/` directory, a dispatch log and a `patrol.log`
containing recorded robot poses. Keep the scene and model files together
when moving them. The demos use planar robot models, virtual door state
messages and single-floor patrols. Local obstacle avoidance, physical
door motion and lift trips would require additional simulation components.

#### Replay the recorded patrol

For the 3D replay, install MuJoCo in a local Python environment:

```bash
python3 -m venv .venv-mujoco
.venv-mujoco/bin/python -m pip install mujoco==3.5.0
```

On macOS, run from a regular Terminal in the repository root:

```bash
PYTHONPATH=examples/mujoco .venv-mujoco/bin/python .venv-mujoco/bin/mjpython \
  -m stage2.replay_patrol mujoco-demo/office/office.xml mujoco-demo/office/patrol.log \
  --follow tinyRobot1 --speed 4
```

For Clinic, use `mujoco-demo/clinic/clinic.xml`, `mujoco-demo/clinic/patrol.log`
and `--follow deliveryRobot_1`. On Linux, omit the
`.venv-mujoco/bin/mjpython` argument. The replay reads the recorded state
and does not require Docker.
