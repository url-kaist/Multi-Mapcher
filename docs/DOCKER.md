# Docker

The images provide clean, separate ROS 1 and ROS 2 environments while using the same Multi-Mapcher source and YAML files.

## Build

Run from the repository root:

```bash
docker build --build-arg BUILD_JOBS=2 \
  -f docker/ros1/Dockerfile -t multi-mapcher:ros1-noetic .

docker build --build-arg BUILD_JOBS=2 \
  -f docker/ros2/Dockerfile -t multi-mapcher:ros2-humble .
```

## Run

Paths in YAML are container paths.
Mount datasets read-only, configuration read-only, and the result directory writable:

```bash
# ROS 1
docker run --rm --network host \
  -v /host/data:/data:ro \
  -v /host/config:/config:ro \
  -v /host/results:/results \
  multi-mapcher:ros1-noetic \
  roslaunch multi_mapcher run.launch \
    dataset_yaml:=/config/dataset.yaml \
    parameters_yaml:=/config/parameters.yaml

# ROS 2
docker run --rm --network host \
  -v /host/data:/data:ro \
  -v /host/config:/config:ro \
  -v /host/results:/results \
  multi-mapcher:ros2-humble \
  ros2 launch multi_mapcher run.launch.py \
    dataset_yaml:=/config/dataset.yaml \
    parameters_yaml:=/config/parameters.yaml
```

Run and verify single-session results before the multi-session YAML.
The images do not include RViz; `--network host` lets a host RViz discover the container node and may be omitted for offline-only runs.
