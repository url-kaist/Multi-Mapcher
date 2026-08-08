#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

fail() {
  printf 'error: %s\n' "$1" >&2
  exit 1
}

if [[ $# -lt 1 ]]; then
  fail "internal ROS version argument is missing"
fi

ros_version="$1"
shift

case "$ros_version" in
  ros1)
    default_image="multi-mapcher:ros1-noetic"
    dockerfile="$repository_root/docker/ros1/Dockerfile"
    launch_command=(roslaunch multi_mapcher run.launch dataset_yaml:=/config/dataset.yaml)
    ;;
  ros2)
    default_image="multi-mapcher:ros2-humble"
    dockerfile="$repository_root/docker/ros2/Dockerfile"
    launch_command=(ros2 launch multi_mapcher run.launch.py dataset_yaml:=/config/dataset.yaml)
    ;;
  *)
    fail "unsupported ROS version: $ros_version"
    ;;
esac

usage() {
  printf 'Usage: ./docker/%s/run_docker.sh DATASET_YAML DATA_ROOT RESULTS_ROOT [PARAMETERS_YAML]\n' \
    "$ros_version"
  printf '\nUse /data for inputs and /results for outputs inside DATASET_YAML.\n'
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

if [[ $# -lt 3 || $# -gt 4 ]]; then
  usage >&2
  exit 2
fi

dataset_yaml="$1"
data_root="$2"
results_root="$3"
parameters_yaml="${4:-}"

[[ -f "$dataset_yaml" ]] || fail "dataset YAML not found: $dataset_yaml"
[[ -d "$data_root" ]] || fail "data root not found: $data_root"
if [[ -n "$parameters_yaml" && ! -f "$parameters_yaml" ]]; then
  fail "parameters YAML not found: $parameters_yaml"
fi

mkdir -p "$results_root"
dataset_yaml="$(realpath "$dataset_yaml")"
data_root="$(realpath "$data_root")"
results_root="$(realpath "$results_root")"
if [[ -n "$parameters_yaml" ]]; then
  parameters_yaml="$(realpath "$parameters_yaml")"
  launch_command+=(parameters_yaml:=/config/parameters.yaml)
fi

image="${MULTI_MAPCHER_IMAGE:-$default_image}"
build_jobs="${BUILD_JOBS:-2}"
rebuild="${MULTI_MAPCHER_REBUILD:-0}"
[[ "$build_jobs" =~ ^[1-9][0-9]*$ ]] || fail "BUILD_JOBS must be a positive integer"
[[ "$rebuild" == "0" || "$rebuild" == "1" ]] || fail "MULTI_MAPCHER_REBUILD must be 0 or 1"

if [[ "$rebuild" == "1" ]] || ! docker image inspect "$image" >/dev/null 2>&1; then
  printf 'Building %s...\n' "$image"
  docker build \
    --build-arg "BUILD_JOBS=$build_jobs" \
    --file "$dockerfile" \
    --tag "$image" \
    "$repository_root"
fi

docker_arguments=(
  run
  --rm
  --init
  --network host
  --user "$(id -u):$(id -g)"
  --env HOME=/tmp
  --volume "$dataset_yaml:/config/dataset.yaml:ro"
  --volume "$data_root:/data:ro"
  --volume "$results_root:/results"
)
if [[ -n "$parameters_yaml" ]]; then
  docker_arguments+=(--volume "$parameters_yaml:/config/parameters.yaml:ro")
fi

exec docker "${docker_arguments[@]}" "$image" "${launch_command[@]}"
