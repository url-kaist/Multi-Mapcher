# Usage

This guide covers the complete ROS workflow:

```text
raw data -> dataset conversion -> external SLAM trajectory
         -> single-session PGO -> verify results
         -> multi-session PGO -> optional iSAE
```

ROS 1 and ROS 2 use the same dataset and parameter YAML files.
The `mode` field selects which pipeline the launch file runs.

## 1. Prepare a dataset

Every session needs LiDAR scans and an **estimated SLAM trajectory**.
Ground truth is optional and is read only for iSAE; never use it as `pose_path`.

### MulRan and HeLiPR

The companion [AutoDataloader](https://github.com/kimdaebeom/dataloader) v0.1.1 or newer converts the raw datasets to Multi-Mapcher's manifest format without ROS:

```bash
python3 -m pip install autodataloader
```

The PyPI distribution is named `autodataloader`; the installed commands retain the `dataloader-` prefix.

```bash
# HeLiPR
dataloader-convert --dataset helipr \
  --source /data/raw/helipr/DCC05 \
  --output /data/converted --sequence DCC05 --link-mode reference
dataloader-validate /data/converted/helipr/DCC05

# MulRan
dataloader-convert --dataset mulran \
  --source /data/raw/mulran/KAIST01 \
  --output /data/converted --sequence KAIST01 --link-mode reference
dataloader-validate /data/converted/mulran/KAIST01
```

`reference` avoids duplicating scans, but the raw paths must remain accessible.
Use `copy` when the converted dataset must be portable.
Conversion does not run SLAM; provide one estimated trajectory per selected sensor/session.

### Custom data

For a simple custom dataset, store numbered `pcd`, `bin_xyz`, or `bin_xyzi` scans in one directory and provide a TUM trajectory:

```text
timestamp tx ty tz qx qy qz qw
```

Timestamps may be seconds or integer nanoseconds.
Configure the session with `input_type: legacy`; see [`legacy_slam_example.yaml`](../config/datasets/legacy_slam_example.yaml).
Reusable dataset and sensor conversion belongs in the companion AutoDataloader package.

## 2. Run single-session PGO

Copy [`converted_dataset_example.yaml`](../config/datasets/converted_dataset_example.yaml) and set `converted_dataset_path`, `sensor`, `pose_path`, and `output_directory`.
Keep local experiment files as `*.local.yaml`.

```yaml
mode: single_session
output_directory: /data/results/single
sessions:
  - name: central
    input_type: converted_dataset
    converted_dataset_path: /data/converted/helipr/DCC05
    sensor: ouster
    pose_path: /data/slam/dcc05/ouster.txt
    pose_format: tum
```

Run the YAML with either ROS interface:

```bash
# ROS 1
roslaunch multi_mapcher run.launch \
  dataset_yaml:=/absolute/path/to/single.local.yaml \
  parameters_yaml:=/absolute/path/to/config/parameters/s2sub.yaml

# ROS 2
ros2 launch multi_mapcher run.launch.py \
  dataset_yaml:=/absolute/path/to/single.local.yaml \
  parameters_yaml:=/absolute/path/to/config/parameters/s2sub.yaml
```

Each session is written under `<output_directory>/<session>/`.
Before moving on, verify:

- `comparison.txt` reports accepted loop constraints;
- `after/pose_graph.g2o` contains more than an odometry chain;
- `after/global_map.pcd` and the optimized trajectory are plausible; and
- the scan paths in `after/scan_references.csv` still exist.

> [!WARNING]
> Do not use a pose-only export for multi-session PGO.
> Multi-Mapcher rejects sessions without a loop edge in `after/pose_graph.g2o` because an odometry-only graph can deform or collapse during optimization.

## 3. Run multi-session PGO

Copy [`multi_result_example.yaml`](../config/datasets/multi_result_example.yaml).
Set each `result_directory` to a verified single-session `after/` directory.
The first session is the central map.

```yaml
mode: multi_session
output_directory: /data/results/multi
sessions:
  - name: central
    input_type: result
    result_directory: /data/results/single/central/after
  - name: query
    input_type: result
    result_directory: /data/results/single/query/after
```

Launch it with the same ROS command, changing only `dataset_yaml` to the multi-session YAML.
Use `s2sub.yaml` first.
The optional `sub2sub.yaml` preset uses larger source and target submaps and requires more time and memory.

Important output files are:

| File | What to check |
|---|---|
| `comparison.txt` | accepted constraints and map MSE |
| `alignments.txt` | initial and optimized anchor transforms |
| `inter_session_loops.csv` | candidate and acceptance records |
| `merged_before.pcd`, `merged_after.pcd` | visual map alignment |
| `isae.txt` | GT-based before/after error, when enabled |

## 4. Evaluate iSAE

iSAE measures the central-to-query alignment error before and after multi-session PGO.
Add the GT path to each result session and enable it in the same multi-session YAML:

```yaml
sessions:
  - name: central
    input_type: result
    result_directory: /data/results/single/central/after
    ground_truth_path: /data/converted/helipr/DCC05/poses/gt_global_ouster.txt
  - name: query
    input_type: result
    result_directory: /data/results/single/query/after
    ground_truth_path: /data/converted/helipr/DCC05/poses/gt_global_livox_avia.txt

isae:
  enabled: true
  central_session: central
  query_session: query
  timestamp_tolerance: 0.2
```

For MulRan, use the converted sequence's `poses/gt.txt`.
If the two GT trajectories are expressed in different world frames, provide the known `gt_world_transform_query_to_central` matrix shown in the dataset template.
Do not estimate that transform from the result being evaluated.

Report iSAE in metres/degrees together with the dataset, LiDAR pair, parameter preset, correspondence count, and map MSE.
Also inspect `merged_after.pcd`; iSAE alone cannot identify every locally implausible solution.

## Input types

| `input_type` | Intended use |
|---|---|
| `converted_dataset` | Single-session input from companion AutoDataloader v0.1.1+ |
| `result` | Verified `after/` output passed to multi-session PGO |
| `legacy` | Custom scans, poses, and optional G2O graph |

All paths in YAML should be absolute.
The complete field examples live in [`config/datasets`](../config/datasets); algorithm settings and their adjustment ranges live in [`config/parameters`](../config/parameters).
