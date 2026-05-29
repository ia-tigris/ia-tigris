<div align="center">
  <h1>IA-TIGRIS: An Incremental and Adaptive Sampling-based Planner for Online Informative Path Planning</h1>
  <h3>IEEE Transactions on Robotics 2026</h3>
  <p>
    <a href="https://bradymoon.com">Brady Moon</a><sup>1</sup> ·
    <a href="https://theairlab.org">Nayana Suvarna</a><sup>1</sup> ·
    <a href="https://andrewjong.github.io">Andrew Jong</a><sup>1</sup> ·
    <a href="https://satrajit-chatterjee.github.io">Satrajit Chatterjee</a><sup>2</sup> ·
    <a href="https://theairlab.org">Junbin Yuan</a><sup>1</sup> ·
    <a href="https://caomuqing.github.io">Muqing Cao</a><sup>1</sup> ·
    <a href="https://theairlab.org">Sebastian Scherer</a><sup>1</sup>
  </p>
  <p><sup>1</sup> Carnegie Mellon University · <sup>2</sup> University at Pennsylvania</p>
  <h3>
    <a href="https://arxiv.org/pdf/2502.15961">Paper</a> |
    <a href="https://ia-tigris.github.io/">Project Page</a> |
    <a href="https://youtu.be/etFLanBdgHs">Video</a> 
  </h3>
</div>

ROS1 (Noetic) workspace for planner, simple simulation, and metrics/benchmark runs.

## Recommended Visualization Approach

- Ubuntu: run ROS natively and use RViz (best experience).
- macOS: run in Docker and use Foxglove Bridge (most reliable).
- macOS RViz via noVNC is available, but treat it as optional/experimental.

## Workspace Layout

This repository is the catkin workspace root:

- `src/` contains ROS packages
- `build/`, `devel/`, `logs/` are generated artifacts

Clone with submodules:

```bash
git clone --recurse-submodules git@github.com:ia-tigris/ia-tigris.git
```

If already cloned, run the following in the repo root to initialize submodules:

```bash
git submodule update --init --recursive
```

## Ubuntu (native) Setup

Prereqs: Ubuntu 20.04 + ROS Noetic.

From repo root:

```bash
source /opt/ros/noetic/setup.bash
sudo apt update
sudo apt install -y \
  python3-empy \
  python3-catkin-tools \
  python3-rosdep \
  python3-vcstool
sudo rosdep init || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -Wno-dev
catkin build --no-status --summarize
source devel/setup.bash
```

### Run: Simple Sim Demo

RViz is enabled by default in `main.launch`.

```bash
roslaunch ipp_planners main.launch \
  config:=fixed-wing \
  planner:=ia-tigris \
  sim:=simple
```

<details>
<summary>Configuration Options</summary>

| Argument | Default | Description |
| --- | --- | --- |
| `config` | `fixed-wing` | Configuration subdirectory to load from `ipp_planners/config/` and `planner_map_interfaces/config/`. |
| `robot_name` | `uav1` | Robot namespace used for planner, belief, and simulator topics. |
| `rviz` | `true` | Launch RViz. |
| `rviz_file` | `ia-tigris.rviz` | RViz config file from `src/ipp_planners/config/rviz_extra/`. |
| `record_bag` | `false` | Launch rosbag recording helpers. |
| `rosbridge` | `false` | Launch `rosbridge_websocket` for browser clients. |
| `foxglove` | `false` | Launch Foxglove Bridge. |
| `foxglove_port` | `8765` | Port used by Foxglove Bridge. |
| `loglevel` | `info` | ROS console logging profile name. |
| `log_plan_metrics` | `false` | Enable planner metric logging to CSV. |
| `planner_metrics_csv_file` | `$(find ipp_planners)/plan_metrics.csv` | Output CSV for planner metrics. |
| `final_path_csv_file` | `$(find ipp_planners)/final_path.csv` | Output CSV for final path logging. |
| `include_cpu_mem_monitor` | `false` | Launch CPU and memory monitor node. |
| `cpu_mem_csv_file` | `cpu_monitor.csv` | CPU monitor CSV filename passed to `cpu_monitor.launch`. |
| `sim` | `false` | Simulator backend: `false`, `simple`, `isaac`. |
| `use_bag_time` | `false` | Use `/clock` from a rosbag instead of wall-clock time. |
| `perception` | `false` | Launch real perception instead of simulated perception. |
| `planner` | `ia-tigris` | Planner to run, for example `ia-tigris`, `mcts_search`, or `false` to skip planner launch. |
| `vis_while_planning` | `false` | Visualize partial plans while planning is running. |

</details>


In a second terminal:

```bash
source devel/setup.bash
rosrun planner_map_interfaces pub_plan_request_from_yaml.py \
  $(rospack find planner_map_interfaces)/config/fixed-wing/plan_requests/plan_request_example.yaml
```

## Docker Setup (macOS / Ubuntu 24.04 / Headless)

For platforms without native ROS Noetic or when running headless, use Docker with Foxglove for visualization.

Install Foxglove first:

- [Foxglove Desktop download](https://foxglove.dev/download)
- [Foxglove Web App](https://app.foxglove.dev/)

**Start the container:**
From the repo root, run:
```bash
docker compose -f src/ipp_planners/docker-compose.yml up -d ros
```

**Stop the container:**
```bash
docker compose -f src/ipp_planners/docker-compose.yml stop ros
```

**Shut down and remove the compose services:**
```bash
docker compose -f src/ipp_planners/docker-compose.yml down
```

**Build the workspace (first time only):**

If the repo already contains host-generated `build/`, `devel/`, `logs/`, or `.catkin_tools/`, remove them before the first Docker build.”

```bash
docker compose -f src/ipp_planners/docker-compose.yml exec ros bash
# Inside container:
cd /workspace
source /opt/ros/noetic/setup.bash
catkin config --extend /opt/ros/noetic
catkin build --no-status --summarize
source devel/setup.bash
```

### Run: Simple Sim Demo

```bash
# Inside the container (or in a new exec session):
roslaunch ipp_planners main.launch \
  config:=fixed-wing \
  planner:=ia-tigris \
  sim:=simple \
  rviz:=false \
  foxglove:=true
```

<details>
<summary>Configuration Options</summary>

| Argument | Default | Description |
| --- | --- | --- |
| `config` | `fixed-wing` | Configuration subdirectory to load from `ipp_planners/config/` and `planner_map_interfaces/config/`. |
| `robot_name` | `uav1` | Robot namespace used for planner, belief, and simulator topics. |
| `rviz` | `true` | Launch RViz. |
| `rviz_file` | `ia-tigris.rviz` | RViz config file from `src/ipp_planners/config/rviz_extra/`. |
| `record_bag` | `false` | Launch rosbag recording helpers. |
| `rosbridge` | `false` | Launch `rosbridge_websocket` for browser clients. |
| `foxglove` | `false` | Launch Foxglove Bridge. |
| `foxglove_port` | `8765` | Port used by Foxglove Bridge. |
| `loglevel` | `info` | ROS console logging profile name. |
| `log_plan_metrics` | `false` | Enable planner metric logging to CSV. |
| `planner_metrics_csv_file` | `$(find ipp_planners)/plan_metrics.csv` | Output CSV for planner metrics. |
| `final_path_csv_file` | `$(find ipp_planners)/final_path.csv` | Output CSV for final path logging. |
| `include_cpu_mem_monitor` | `false` | Launch CPU and memory monitor node. |
| `cpu_mem_csv_file` | `cpu_monitor.csv` | CPU monitor CSV filename passed to `cpu_monitor.launch`. |
| `sim` | `false` | Simulator backend: `false`, `simple`, `isaac`. |
| `use_bag_time` | `false` | Use `/clock` from a rosbag instead of wall-clock time. |
| `perception` | `false` | Launch real perception instead of simulated perception. |
| `planner` | `ia-tigris` | Planner to run, for example `ia-tigris`, `mcts_search`, or `false` to skip planner launch. |
| `vis_while_planning` | `false` | Visualize partial plans while planning is running. |

</details>

**Connect Foxglove to:** `ws://localhost:8765`

In Foxglove:

1. Open Foxglove Desktop (or Web App).
2. Click `Open connection`.
3. Choose `WebSocket`.
4. Enter `ws://localhost:8765`.
5. Start streaming and load our layout file `foxglove_layout.json`.

**Send a plan request (in another terminal):**
```bash
docker compose -f src/ipp_planners/docker-compose.yml exec ros bash -c \
  "source /workspace/devel/setup.bash && rosrun planner_map_interfaces pub_plan_request_from_yaml.py \$(rospack find planner_map_interfaces)/config/fixed-wing/plan_requests/plan_request_example.yaml"
```

The workspace is mounted as a volume (`../../:/workspace`), so build artifacts (`build/`, `devel/`, `logs/`) appear on the host.


### macOS Optional: RViz via noVNC

From repo root on host:

```bash
ENABLE_HEADLESS_DISPLAY=1 docker compose -f src/ipp_planners/docker-compose.yml --profile vnc up -d
docker compose -f src/ipp_planners/docker-compose.yml exec ros bash
```

Notes:

- `ENABLE_HEADLESS_DISPLAY=1` is required for RViz/noVNC mode.
- Apple Silicon (M1/M2/M3): the `novnc` image is `linux/amd64`, so it runs via emulation.
If Docker asks, enable x86/amd64 emulation (Rosetta) in Docker Desktop settings.

Inside container:

```bash
roslaunch ipp_planners main.launch \
  config:=fixed-wing \
  planner:=ia-tigris \
  sim:=simple
```

<details>
<summary>Configuration Options</summary>

| Argument | Default | Description |
| --- | --- | --- |
| `config` | `fixed-wing` | Configuration subdirectory to load from `ipp_planners/config/` and `planner_map_interfaces/config/`. |
| `robot_name` | `uav1` | Robot namespace used for planner, belief, and simulator topics. |
| `rviz` | `true` | Launch RViz. |
| `rviz_file` | `ia-tigris.rviz` | RViz config file from `src/ipp_planners/config/rviz_extra/`. |
| `record_bag` | `false` | Launch rosbag recording helpers. |
| `rosbridge` | `false` | Launch `rosbridge_websocket` for browser clients. |
| `foxglove` | `false` | Launch Foxglove Bridge. |
| `foxglove_port` | `8765` | Port used by Foxglove Bridge. |
| `loglevel` | `info` | ROS console logging profile name. |
| `log_plan_metrics` | `false` | Enable planner metric logging to CSV. |
| `planner_metrics_csv_file` | `$(find ipp_planners)/plan_metrics.csv` | Output CSV for planner metrics. |
| `final_path_csv_file` | `$(find ipp_planners)/final_path.csv` | Output CSV for final path logging. |
| `include_cpu_mem_monitor` | `false` | Launch CPU and memory monitor node. |
| `cpu_mem_csv_file` | `cpu_monitor.csv` | CPU monitor CSV filename passed to `cpu_monitor.launch`. |
| `sim` | `false` | Simulator backend: `false`, `simple`, `isaac`. |
| `use_bag_time` | `false` | Use `/clock` from a rosbag instead of wall-clock time. |
| `perception` | `false` | Launch real perception instead of simulated perception. |
| `planner` | `ia-tigris` | Planner to run, for example `ia-tigris`, `mcts_search`, or `false` to skip planner launch. |
| `vis_while_planning` | `false` | Visualize partial plans while planning is running. |

</details>

Open:

- `http://localhost:8080`

## Metrics / Monte Carlo Sweeps

```bash
roslaunch metrics sim_mc_runs.launch \
  config:=fixed-wing \
  sim:=simple \
  include_cpu_mem_monitor:=true \
  rviz:=true
```

<details>
<summary>Configuration Options</summary>

| Argument | Default | Description |
| --- | --- | --- |
| `config` | `fixed-wing` | Configuration subdirectory to load from `ipp_planners/config/` and `planner_map_interfaces/config/`. |
| `robot_name` | `uav1` | Robot name used by downstream metrics and optional recording helpers. |
| `rviz` | `false` | Launch RViz for the metrics workflow. |
| `rosbridge` | `false` | Reserved toggle for rosbridge-style clients in this launch flow. |
| `record` | `false` | Launch the metrics recording helper from `metrics.launch`. |
| `sim` | `false` | Simulator backend, typically `simple` for Monte Carlo runs. |
| `mc_config` | `mc_test_random.yaml` | Monte Carlo configuration file from `src/ipp_metrics/config/`. |
| `include_cpu_mem_monitor` | `false` | Launch CPU and memory monitor node. |
| `cpu_mem_csv_file` | `cpu_monitor.csv` | CPU monitor CSV filename passed to `cpu_monitor.launch`. |
| `foxglove` | `false` | Launch Foxglove Bridge. |
| `foxglove_port` | `8765` | Port used by Foxglove Bridge. |
| `loglevel` | `info` | ROS console logging profile name. |
| `log_plan_metrics` | `true` | Enable planner metric logging during sweeps. |
| `plan_metrics_csv_directory` | `$(find metrics)/sim_mc_runs/search_scenario_1/` | Output directory for metrics CSV files and saved configs. |
| `vis_while_planning` | `false` | Visualize partial plans while planning is running. |
| `rviz_file` | `metrics_sim_mc.rviz` | RViz config file from `src/ipp_planners/config/rviz_extra/`. |
| `planner` | `ia-tigris` | Planner to run during the sweep. |

</details>

## Benchmarks & Testing

For isolated testing, reproducibility, or CI (platforms without native ROS), use the benchmark script:

```bash
src/ipp_planners/scripts/build_test_benchmark.sh
```

This builds an isolated Docker image with the full workspace (no host artifacts), runs unit tests and benchmarks, and saves results to `src/ipp_planners/test_results/<timestamp>/`.

Options:
- `-b true/false` - Build image from scratch
- `-u true/false` - Run unit tests
- `-t true/false` - Run benchmarks
- `-l true/false` - Run tests locally (no Docker)

## ipp_planners Dockerfiles (Current State)

- Active image: [src/ipp_planners/Dockerfile](src/ipp_planners/Dockerfile) (used by [src/ipp_planners/docker-compose.yml](src/ipp_planners/docker-compose.yml) and [src/ipp_planners/scripts/build_test_benchmark.sh](src/ipp_planners/scripts/build_test_benchmark.sh)).

Default output directory is configured in:

- `src/ipp_metrics/launch/sim_mc_runs.launch`
