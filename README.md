<div align="center">

# Multi-Mapcher

**Loop Closure Detection-Free Heterogeneous LiDAR Multi-Session SLAM**

[![arXiv](https://img.shields.io/badge/arXiv-2511.00635-B31B1B?logo=arxiv)](https://arxiv.org/abs/2511.00635) [![IEEE T-IV](https://img.shields.io/badge/IEEE%20T--IV-10.1109%2FTIV.2025.3635064-00629B?logo=ieee)](https://doi.org/10.1109/TIV.2025.3635064) [![ROS 1](https://img.shields.io/badge/ROS%201-Noetic-22314E?logo=ros)](#ros-1-noetic) [![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](#ros-2-humble) [![License](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

</div>

<p align="center">
  <a href="docs/assets/multi-mapcher-demo.mp4">
    <img src="docs/assets/multi-mapcher-demo.jpg"
         alt="Multi-Mapcher heterogeneous LiDAR multi-session mapping demo"
         width="80%">
  </a>
  <br>
</p>

## Build and usage

<a id="prerequisites"></a>
<details>
<summary><strong>Prerequisites</strong></summary>

| Interface | Tested environment |
|---|---|
| ROS 1 | Ubuntu 20.04, ROS Noetic |
| ROS 2 | Ubuntu 22.04, ROS Humble |

The shared core requires C++17, CMake 3.16+, Eigen3, GTSAM, PCL, and yaml-cpp.
Docker users can skip the native dependency installation.

```bash
sudo apt update
sudo apt install software-properties-common
sudo add-apt-repository -y ppa:borglab/gtsam-release-4.2
sudo apt update
sudo apt install git build-essential cmake libeigen3-dev libgtsam-dev \
  libpcl-dev libyaml-cpp-dev
```

Clone the Multi-Mapcher:

```bash
git clone --recurse-submodules https://github.com/url-kaist/multi-mapcher.git
```

</details>

<a id="ros-1-noetic"></a>
<details>
<summary><strong>ROS 1 Noetic</strong></summary>

Clone the repository into `<catkin_ws>/src/multi-mapcher`, then:

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash

roslaunch multi_mapcher run.launch \
  dataset_yaml:=/absolute/path/to/dataset.yaml
```

</details>

<a id="ros-2-humble"></a>
<details>
<summary><strong>ROS 2 Humble</strong></summary>

Clone the repository into `<colcon_ws>/src/multi-mapcher`, then:

```bash
colcon build --packages-select multi_mapcher \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

ros2 launch multi_mapcher run.launch.py \
  dataset_yaml:=/absolute/path/to/dataset.yaml
```

The dataset YAML selects `mode: single_session` or `mode: multi_session`.
Both ROS versions use the same YAML files and C++ core.

</details>

<details>
<summary><strong>Workflow and guides</strong></summary>

1. Convert MulRan or HeLiPR and provide an estimated SLAM trajectory for every LiDAR session.
2. Run `single_session` and inspect each generated `after/` result.
3. Use those verified `after/` directories as the `multi_session` inputs.
4. Enable iSAE in the multi-session YAML when ground truth is available.

- Start with [`config/parameters/s2sub.yaml`](config/parameters/s2sub.yaml).
- [`sub2sub.yaml`](config/parameters/sub2sub.yaml) is an optional, slower preset that uses larger source and target submaps.
- Default values and adjustment ranges are documented directly in both YAML files.
- See the [usage guide](docs/USAGE.md) for MulRan/HeLiPR conversion, dataset YAML, single-to-multi execution, outputs, and iSAE.
- Container commands are in [Docker](docs/DOCKER.md).

</details>

> [!WARNING]
> Multi-session optimization requires the intra-session loop constraints saved in each `after/pose_graph.g2o`.
> A pose-only trajectory has only an odometry chain and can deform or collapse during optimization.

## Citation

If this repository supports your research, please cite our Multi-Mapcher paper:

```bibtex
@article{lim2026multimapcher,
  title   = {{Multi-Mapcher: Loop Closure Detection-Free Heterogeneous LiDAR
             Multi-Session SLAM Leveraging Outlier-Robust Registration for
             Autonomous Vehicles}},
  author  = {Lim, Hyungtae and Kim, Daebeom and Myung, Hyun},
  journal = {IEEE Transactions on Intelligent Vehicles},
  volume  = {11},
  number  = {2},
  pages   = {338--351},
  year    = {2026},
  doi     = {10.1109/TIV.2025.3635064}
}
```

## Acknowledgements

The anchor-node-based pose-graph formulation and the original `BetweenFactorWithAnchoring` implementation were adapted from [LT-mapper](https://github.com/gisbi-kim/lt-mapper).

## License

Multi-Mapcher is released under the [GNU General Public License v3.0 only](LICENSE) (`GPL-3.0-only`).
Bundled and adapted third-party components retain their respective copyright and license notices.
