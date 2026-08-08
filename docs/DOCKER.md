# Docker

The ROS 1 and ROS 2 helper scripts build their image on first use, mount the required paths, and run Multi-Mapcher as the current user.

## Dataset paths

Docker dataset YAML files must use container paths:

- Read-only inputs are under `/data`.
- Outputs are under `/results`.
- The helper mounts the selected YAML as `/config/dataset.yaml`.

For example, a host trajectory at `/host/data/slam/poses.txt` becomes `/data/slam/poses.txt`, and the following output is written to `/host/results/single`:

```yaml
mode: single_session
output_directory: /results/single
sessions:
  - name: session_00
    input_type: converted_dataset
    converted_dataset_path: /data/converted/helipr/DCC05
    sensor: ouster
    pose_path: /data/slam/poses.txt
```

## Run

Run from the repository root with the dataset YAML, host data root, and host results root:

```bash
# ROS 1 Noetic
./docker/ros1/run_docker.sh \
  /host/config/single.yaml /host/data /host/results

# ROS 2 Humble
./docker/ros2/run_docker.sh \
  /host/config/single.yaml /host/data /host/results
```

The default parameter preset is `s2sub.yaml`.
Pass a host parameter YAML as the optional fourth argument to override it:

```bash
./docker/ros2/run_docker.sh \
  /host/config/single.yaml /host/data /host/results \
  /host/config/parameters.yaml
```

The first run builds `multi-mapcher:ros1-noetic` or `multi-mapcher:ros2-humble` automatically.
Set `MULTI_MAPCHER_REBUILD=1` to rebuild after source changes, `BUILD_JOBS` to control build parallelism, or `MULTI_MAPCHER_IMAGE` to use another image tag.

Run and inspect every single-session result before multi-session PGO.
A multi-session YAML can reuse those outputs through paths such as `/results/single/central/after`.
The images do not include RViz, but host networking allows a host RViz to subscribe to the published topics.
