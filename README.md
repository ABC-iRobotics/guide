# GUIDE Framework

[![Version](https://img.shields.io/github/v/tag/ABC-iRobotics/guide?filter=v*&sort=semver&label=version&color=blue)](https://github.com/ABC-iRobotics/guide/tags)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Isaac Sim 6.0.1](https://img.shields.io/badge/Isaac%20Sim-6.0.1-76B900?logo=nvidia&logoColor=white)](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Control: OSCBF](https://img.shields.io/badge/control-OSCBF-orange)](https://github.com/StanfordASL/oscbf)
[![MoveIt 2 optional](https://img.shields.io/badge/MoveIt%202-optional-lightgrey)](https://moveit.picknik.ai/main/index.html)
[![LeRobot 0.7.0, dataset v3.0](https://img.shields.io/badge/LeRobot-0.7.0%20%C2%B7%20dataset%20v3.0-FFD21E)](https://github.com/huggingface/lerobot)
[![pixi](https://img.shields.io/badge/env-pixi-yellow?logo=prefix&logoColor=white)](https://pixi.sh/)
[![GUIDE paper DOI](https://img.shields.io/badge/GUIDE%20DOI-10.1109%2FSISY67000.2025.11205394-informational)](https://doi.org/10.1109/SISY67000.2025.11205394)
[![GUIDE-EX paper DOI](https://img.shields.io/badge/GUIDE--EX%20DOI-10.1109%2FSISY71351.2026.11738457-informational)](https://doi.org/10.1109/SISY71351.2026.11738457)
![repo size](https://img.shields.io/github/repo-size/ABC-iRobotics/guide)
![GitHub Repo stars](https://img.shields.io/github/stars/ABC-iRobotics/guide)
![GitHub forks](https://img.shields.io/github/forks/ABC-iRobotics/guide)

## Introduction
The **GUIDE** framework is a modular, scalable, and task-agnostic imitation learning framework for robotics. It interfaces **Isaac Sim** with *ROS 2 Jazzy* and drives each robot with an **OSCBF** controller (operational-space control with control barrier functions) inside the physics step, with **MoveIt 2** kept as an optional per-robot controller, allowing users to specify complex manipulation tasks, orchestrate simulation environments, and seamlessly record expert demonstrations.

The resulting demonstrations are saved natively in the [LeRobot dataset format](https://github.com/huggingface/lerobot?tab=readme-ov-file#the-lerobotdataset-format).

A **task** is an ordinary ROS 2 package: a scene (a USD file, a `Scene` class and four YAML
files that say what to randomize, how to reset, and what counts as success) and a **solver**
that knows how to do the task. GUIDE runs Isaac Sim as a ROS 2 node that loads any number of
such scenes side by side and answers the solver's service calls: randomize, read a pose,
check for a collision or for success, start and stop recording. The solver is a **GUIDE-EX**
tree: composite nodes on the layers of a procedure (task, subtask, sequence, step), each with
its own success condition and recovery, driving the robot through its controller. Under
`controller: oscbf` (the shipped setting) the solver publishes motion targets and GUIDE runs
[`guide_motion`](guide_motion/README.md)'s planner and OSCBF controller in Isaac's physics step;
under `controller: moveit` a MoveIt 2 `move_group` plans and streams joint commands. Every episode the
tree completes becomes a LeRobot episode: RGB, depth and instance segmentation per camera, the
joint and end-effector state, the commands, and a language prompt per layer.

```mermaid
flowchart LR
    U["ros2 service call<br/>generate_demonstration"] --> S["Solver<br/>(GUIDE-EX tree)"]
    T["Task package<br/>scene + config"] -->|Register| G["GUIDE node<br/>(Isaac Sim scenes)"]
    S -->|"Randomize, PoseRequest,<br/>IsSuccess, recording"| G
    S -->|"motion targets<br/>(controller: oscbf)"| C["OSCBF controller<br/>(in the physics step)"] --> G
    S -.->|"controller: moveit"| M["MoveIt 2<br/>(optional)"] -.->|joint commands| G
    G --> D["LeRobot dataset<br/>+ GUIDE metadata"]
```

What comes out of the box:
- two Franka FR3 tasks, `block_bin` (put a block in a bin) and `cube_stack` (stack four cubes
  in a drawn order, with procedure, task and subtask prompts);
- seeded randomization with a recorded draw per episode, and **zones** to stratify a dataset
  over the workspace;
- several scenes in one simulator, each generating its own dataset;
- the end-effector pose recorded relative to the robot's base, so data from any scene lines up.

## Contents

- [Repository Structure](#repository-structure)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Branches](#branches)
- [Usage](#usage)
- [Docker](#docker)
- [Writing a task](#writing-a-task)
  - [Zoned randomization](#zoned-randomization)
- [Recorded data](#recorded-data)
  - [Dataset metadata](#dataset-metadata)
- [Troubleshooting](#troubleshooting)
- [Known gaps](#known-gaps)
- [Author](#author)
- [Citation (BibTeX)](#citation-bibtex)
- [Acknowledgements](#acknowledgements)
- [License](#license)

## Repository Structure
This repository contains the full GUIDE framework and serves as the main entry point. Each
part has its own README:
```
guide/
|-- guide_msgs/        ROS 2 interfaces
|-- guide_core/        the simulator node
|-- guide_ex/          GUIDE-EX
|-- guide_motion/      S2b motion layer (external/oscbf: OSCBF submodule)
|-- guide_tasks/       block_bin, cube_stack
|-- docker/            Dockerfile, container runner, mock simulator
|-- scripts/           stand-alone dataset scripts
|-- docs/              design notes and studies
|-- modules/           git submodules: pymoveit2, irob_lerobot_ros, irob_franka_ros2
|-- pixi.toml          Python environment (with pixi.lock)
|-- INSTALLATION.md    install and run guide (Isaac Sim 6.0.1; the earlier 5.1 port kept as history)
`-- TODO.md            deferred work
```

| Part | What it is | README |
|---|---|---|
| `guide_msgs` | every ROS 2 message and service GUIDE uses | [guide_msgs/README.md](guide_msgs/README.md) |
| `guide_core` | the simulator node: Isaac Sim runtime, scenes, recorder | [guide_core/README.md](guide_core/README.md) |
| `guide_ex` | GUIDE-EX: composite nodes, steps (motion, gripper, scene queries), utilities | [guide_ex/README.md](guide_ex/README.md) |
| `guide_motion` | plain-Python motion layer: targets, Pink IK planner, OSCBF control, robot descriptions; `external/oscbf` is the OSCBF submodule | [guide_motion/README.md](guide_motion/README.md) |
| `guide_tasks` | the tasks: `block_bin`, `cube_stack` here; `peg_transfer` and `libero` on their task branches | [guide_tasks/README.md](guide_tasks/README.md) |
| `docker` | container image, runner, mock simulator | [docker/README.md](docker/README.md) |
| `scripts` | `install.sh`, `slice_joint_space.py` | [scripts/README.md](scripts/README.md) |
| `docs` | design notes, task-authoring pages, troubleshooting | [docs/README.md](docs/README.md) |

- `modules/` holds the git submodules `pymoveit2`, `irob_lerobot_ros` and `irob_franka_ros2`
  (see [Installation](#installation), step 2). `modules/lerobot` is no longer used by the install
  (lerobot comes from PyPI); it is kept as a source reference only.
- `pixi.toml` and `pixi.lock` pin the Python environment (step 3); `.pixi/` is git-ignored.
- Two companion packages are kept outside this repository: `block_bin_eval` (policy
  evaluation for `block_bin`) and `guide_dataset_tools` (building, merging and inspecting
  LeRobot datasets).

Lists of things to choose from live in catalogues next to the README that uses them:

| Catalogue | Lists |
|---|---|
| [guide_msgs/CATALOGUE.md](guide_msgs/CATALOGUE.md) | every message and service, with fields |
| [guide_core/CATALOGUE.md](guide_core/CATALOGUE.md) | the simulator's services, topics and scripts |
| [guide_core/.../ros/CATALOGUE.md](guide_core/guide_core/ros/CATALOGUE.md) | each service and the callback that serves it |
| [guide_core/.../commands/CATALOGUE.md](guide_core/guide_core/core/commands/CATALOGUE.md) | every Isaac-side command (`call`, instruction files) |
| [guide_ex/guide_ex/CATALOGUE.md](guide_ex/guide_ex/CATALOGUE.md) | every GUIDE-EX leaf and library recipe, with inputs and outputs (generated) |
| [guide_ex/.../core/CATALOGUE.md](guide_ex/guide_ex/core/CATALOGUE.md) | composite kinds, modes, states and events |
| [guide_ex/.../recipe/CATALOGUE.md](guide_ex/guide_ex/recipe/CATALOGUE.md) | recipe CLI commands, recover triggers, node types, pose forms |
| [guide_motion/CATALOGUE.md](guide_motion/CATALOGUE.md) | planner goal modes and controller modes |
| [guide_motion/.../robots/CATALOGUE.md](guide_motion/guide_motion/robots/CATALOGUE.md) | robot profiles (`fr3`, `panda`) |
| [guide_tasks/CATALOGUE.md](guide_tasks/CATALOGUE.md) | the tasks and the branches they live on |
| [guide_tasks/block_bin/CATALOGUE.md](guide_tasks/block_bin/CATALOGUE.md) | block_bin's recipes and variants |

## Prerequisites

- [Ubuntu 24.04](https://ubuntu.com/)
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- [MoveIt 2 (Jazzy)](https://moveit.picknik.ai/main/index.html): needed to build even when every robot runs
  OSCBF, because the task packages depend on `franka_fr3_moveit_config` and `irob_lerobot_ros` imports
  `pymoveit2`; it only runs under `controller: moveit`
- NVIDIA GPU with a recent driver (Isaac Sim 6.0 requirement)
- [`pixi`](https://pixi.sh/) >= 0.84 — creates the Python 3.12 environment from `pixi.toml`

```bash
# Ubuntu 24.04 with ROS 2 Jazzy (ros-base) installed:
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  git curl build-essential cmake psmisc iproute2 \
  python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager \
  ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners-ompl ros-jazzy-moveit-kinematics \
  ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-configs-utils \
  ros-jazzy-moveit-ros-planning-interface ros-jazzy-pick-ik ros-jazzy-std-srvs \
  ros-jazzy-ros-testing ros-jazzy-ament-cmake-clang-format \
  libgl1 libglu1-mesa libvulkan1 libegl1 libxt6 libxrandr2 libxi6 libsm6 libice6
sudo rosdep init 2>/dev/null || true   # Register installs a task's system dependencies with rosdep
rosdep update
curl -fsSL https://pixi.sh/install.sh | bash
export PATH="$HOME/.pixi/bin:$PATH"    # the installer puts pixi on the PATH of new shells only
```

> **Isaac Sim 6.0.1** is installed from PyPI into a pixi environment during
> [Installation](#installation) — no standalone install is needed. Because 6.0 runs on **Python 3.12,
> the same interpreter as ROS 2 Jazzy**, ROS 2 works *natively* (no bundled rclpy, no message overlay).

## Installation

The short version; [INSTALLATION.md](INSTALLATION.md) has the reasons behind each step.

> **Guided install.** After step 1 has cloned GUIDE, [`scripts/install.sh`](scripts/install.sh)
> runs the [Prerequisites](#prerequisites) and steps 1-4 for the user. It asks about the optional
> parts once, at the start: the system packages (sudo), the `lr061` environment,
> `~/.colcon/defaults.yaml`, the Cyclone DDS settings in the shell rc file, and a test run. It
> then shows each step with an elapsed-time counter, skips work that is already done, and logs to
> `~/ros2_ws/log/guide_install_*.log`. `-y` takes the defaults; `--dry-run` prints the plan.

**1. Create the workspace and clone the packages** into `src/`:
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b dev https://github.com/ABC-iRobotics/guide.git
git clone -b jazzy https://github.com/ABC-iRobotics/irob_franka_description.git franka_description
git clone https://github.com/PickNikRobotics/topic_based_ros2_control.git
```

**2. Fetch GUIDE's submodules** at the commits it pins: `irob_lerobot_ros`, `irob_franka_ros2`,
`pymoveit2` (under `modules/`) and `oscbf` (under `guide_motion/external/`). Don't use
`--recursive`: `irob_lerobot_ros`'s own nested lerobot must stay uninitialised
([INSTALLATION.md](INSTALLATION.md) §1). `modules/lerobot` is not needed:
```bash
git -C ~/ros2_ws/src/guide submodule update --init \
  modules/irob_lerobot_ros modules/irob_franka_ros2 modules/pymoveit2 guide_motion/external/oscbf
```

**3. Create the Python 3.12 environment** (Isaac Sim 6.0.1, torch, lerobot 0.7.0, the GUIDE
packages) from `pixi.toml` and `pixi.lock`, which are the source of truth; `--locked` fails
instead of re-solving if the lock is out of date:
```bash
cd ~/ros2_ws/src/guide
pixi install --locked        # -> .pixi/envs/default/bin/python
```
> Isaac Sim, torch (cu130) and the other packages come from PyPI and the NVIDIA and PyTorch
> indexes, all pinned in `pixi.toml`. lerobot 0.7.0 itself comes from PyPI unchanged: where its
> pins clash with Isaac's, pixi's `dependency-overrides` decide (`numpy==2.3.1` and
> `filelock==3.25.2` from Isaac, `click>=8.4.2` for lerobot's huggingface-hub), so no patched
> lerobot build is needed. The previous environment (lerobot 0.6.1, the old uv `.venv`) stays
> available as `pixi install --locked -e lr061`. Why: [INSTALLATION.md](INSTALLATION.md), section 2.

**4. Build the workspace** (colcon still builds with the system `/usr/bin/python3`; `.pixi/` is
hidden, so colcon skips it):
```bash
source /opt/ros/jazzy/setup.bash          # or setup.zsh
cd ~/ros2_ws
colcon build
source install/setup.bash                 # or setup.zsh
```

## Branches

- `main` holds the releases; `dev` is development. One version covers the whole repository, kept in tags
  (`vMAJOR.MINOR.PATCH`); `git describe` names the version of any commit.
- `feat/<name>` branches off `dev` and merges back with one `--no-ff` merge: +1 minor.
- `fix/<name>` branches off the branch it fixes (`dev` or a feature branch) and merges back into it: +1 patch.
  A hotfix on `main` reaches `dev` by cherry-pick. A major version is a deliberate release decision.
- `task/<name>` branches off `dev` and holds one task. When the task needs a newer `dev` feature, merge `dev`
  into the task. Task-only features merge back into the task branch. A task merges into `dev` once it has
  produced a dataset of at least 100 episodes.
- A task version is `<GUIDE major>.<GUIDE minor>.<task changes>`, tagged `<task>/vX.Y.Z` on its branch.

## Usage

Every terminal that talks to GUIDE uses Cyclone DDS with the bundled localhost config (see
[Troubleshooting](#troubleshooting)):
```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/ros2_ws/install/guide_core/share/guide_core/config/cyclonedds_localhost.xml
```

Launch GUIDE from the `guide_core` package. This starts a singleton Isaac Sim instance
through the pixi interpreter (`.pixi/envs/default/bin/python`, accepting the Isaac EULA
automatically) and a ROS 2 node that can register new scenes as needed. Source ROS 2 Jazzy and the
workspace first: the pixi Python imports `rclpy` and `guide_msgs` from them.

```bash
ros2 launch guide_core bringup.launch.py
```
> The first launch spends ~2 minutes compiling RTX shaders before the viewport appears.

Register a task's scene with the simulator, then launch the task from `guide_tasks`. For
example, the `block_bin` pick-and-place demonstration task (its launch file starts the task's
solver node, under the pixi interpreter, for each scene; the shipped controller is `oscbf`, so no
MoveIt is started, see [Known gaps](#known-gaps)):

```bash
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'block_bin'}"
ros2 launch block_bin bringup.launch.py
```

```bash
# Register can also fetch a task (a directory or s3://bucket/task.tar.gz), build it with its
# dependencies, and start its solver (plus MoveIt under controller: moveit) -- one call instead of two:
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'block_bin', bringup: true}"
```

In a separate terminal, trigger demonstration generation via a ROS 2 service. `path` is the
directory the dataset is written under (empty means `~/dataset`); `zones` and `counts` are
parallel arrays saying how many successful episodes to record per zone:

```bash
# 5 free (unstratified) demonstrations — empty zones means "draw anywhere in the region"
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/block_bin', zones: [], counts: [5]}"

# 4 demonstrations with the target cube in zone 2, and 10 in zone 10
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/block_bin', zones: [2, 10], counts: [4, 10]}"

# 5 demonstrations in EVERY zone — zone -1 sweeps the whole grid
# (block_bin has 12 zones, so this records 60 episodes)
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/block_bin', zones: [-1], counts: [5]}"
```
Counts are *successful* episodes: a failed attempt is discarded and retried, so the episode
count is exact regardless of the task's success rate. The dataset is saved in the LeRobot
format to `<path>/dataset_<sim id>_<scene id>_<YYYY_MM_DD_HH_MM_SS>/`.
*(Exact launch commands and service calls depend on the instantiated task configuration.)*

`cube_stack` runs the same way: register `{path: 'cube_stack'}`, launch
`ros2 launch cube_stack bringup.launch.py`, and generate with `path: '~/dataset/cube_stack'`
(its grid has 10 zones).

**Several scenes.** Register the task once per scene (`Scene_0`, `Scene_1`, …) and launch its
bring-up with `num_env:=N`; each scene's `generate_demonstration` writes its own dataset. Run
**one GUIDE simulator per machine**: a second one takes over the recorder's port and kills the
first one's recorder.

## Docker

GUIDE also runs in containers: one image per task (`guide-<task>`), one simulator per GPU, several
scenes per simulator. GUIDE, the task, the pixi environment and the Isaac extensions GUIDE enables
are all built into the image; nothing is compiled or fetched when it runs, except Isaac's scene
assets and shaders, which go into a cache volume on first use.

**Host setup** (once per GPU node, needs sudo): Docker Engine, and the NVIDIA Container Toolkit
as Docker's *default* runtime — swarm services cannot request GPUs, so every container on a GPU
node runs under it.
```bash
# Docker Engine, from Docker's apt repository
sudo apt-get update && sudo apt-get install -y ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) stable" \
  | sudo tee /etc/apt/sources.list.d/docker.list
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker $USER   # log out and back in

# NVIDIA Container Toolkit as the default runtime
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker --set-as-default
sudo systemctl restart docker
```
Check: every GPU is listed without `--gpus`. The runtime hands a container the GPUs only when
the container sets `NVIDIA_VISIBLE_DEVICES` (the GUIDE images do):
```bash
docker run --rm -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=utility ubuntu:24.04 nvidia-smi -L
```

**Swarm** (deferred: the task images don't use it yet; once, on the manager node): the GPU-node label, the private `guide-net` overlay that
carries ROS 2, the `guide-egress` overlay for internet access, and the S3 key as a swarm secret.
```bash
docker swarm init
docker node update --label-add guide.gpu=a4000 $(docker node ls -q --filter role=manager)
docker network create -d overlay --attachable --internal --opt encrypted --subnet 10.42.0.0/24 guide-net
docker network create -d overlay --attachable guide-egress
mkdir -p docker/secrets   # git-ignored
printf '[default]\naws_access_key_id = guide\naws_secret_access_key = guidesecret\n' > docker/secrets/guide_s3
docker secret create guide_s3 docker/secrets/guide_s3
docker network ls --filter name=guide   # guide-net and guide-egress, both "overlay"
```
The `guide_s3` key above is the local MinIO test key; for real runs it is replaced by the Ceph
key, write-only and scoped to one bucket/prefix. Every further GPU node joins with the
`docker swarm join` command that `docker swarm init` prints, gets the `guide.gpu=a4000` label, and
needs ESP (IP protocol 50), 2377/tcp, 7946/tcp+udp and 4789/udp open between the nodes.

**Build** from a checkout of the task's branch (`task/<name>`), submodules first. `TASK` is the
task's ROS package name. The `test` image runs the guide_core, guide_ex, task and runner tests
(no GPU); `runtime` is the image that records: no colcon or colcon `build/`/`log/`, and nothing
compiles when it runs (ROS `-dev` packages still pull gcc and cmake in).
```bash
git submodule update --init modules/irob_lerobot_ros modules/irob_franka_ros2 modules/pymoveit2 guide_motion/external/oscbf
TASK=peg_transfer
docker build -f docker/Dockerfile --target test --build-arg TASK=$TASK -t guide-$TASK:test . \
  && docker run --rm guide-$TASK:test
V=$(git describe --tags --match "$TASK/v*"); V=${V#*/}   # task tag peg_transfer/v2.15.3 -> v2.15.3
docker build -f docker/Dockerfile --target runtime --build-arg TASK=$TASK \
  --build-arg VERSION=$V --build-arg REVISION=$(git rev-parse HEAD) -t guide-$TASK:$V .
```
The first build takes about an hour (Isaac Sim, torch and lerobot into the pixi environment) and
the runtime image is about 41 GB. That environment layer depends only on `pixi.toml`, `pixi.lock`
and `guide_motion/`, so every later build on the host, of any task, reuses it.

**One simulator on a plan**: record, deliver to a folder, exit.
```bash
mkdir -p ~/dataset/peg_transfer   # the output folder must exist
printf 'jobs:\n  - {task: peg_transfer, zones: [], counts: [5]}\n' > plan.yaml
docker run --rm -v guide-kit-cache:/v ubuntu:24.04 mkdir -p /v/cache /v/nv /v/kit /v/optix   # once per host
docker run --rm --init --shm-size=8g --gpus '"device=0"' \
  -e GUIDE_PLAN=/plan.yaml -e GUIDE_OUTPUT=/out -e GUIDE_MAX_SCENES=1 \
  -v "$PWD/plan.yaml:/plan.yaml:ro" -v ~/dataset/peg_transfer:/out -v guide-scratch:/scratch \
  --mount type=volume,src=guide-kit-cache,dst=/root/.cache,volume-subpath=cache \
  --mount type=volume,src=guide-kit-cache,dst=/root/.nv,volume-subpath=nv \
  --mount type=volume,src=guide-kit-cache,dst=/root/ros2_ws/src/guide/.pixi/envs/default/lib/python3.12/site-packages/isaacsim/kit/cache,volume-subpath=kit \
  --mount type=volume,src=guide-kit-cache,dst=/var/tmp/OptixCache_root,volume-subpath=optix \
  guide-peg_transfer:$V
```
The container renders on the first GPU it is given (`GUIDE_RENDER_DEVICE=cuda:0`; `-e` overrides
it, as on the host). `guide-kit-cache` keeps Isaac's shader and asset caches between runs (Docker
26 or newer for `volume-subpath`): the first run on a host compiles shaders and downloads the
scene assets, which takes minutes; later runs start from the cache.

The runner (`docker/runner/guide_container.py`) starts GUIDE, registers each job's task with its
bring-up, spreads the jobs over `GUIDE_MAX_SCENES` scenes, and moves every finished dataset to
`<output>/Sim_<id>/dataset_<sim>_<scene>_<time>/`, owned by the output folder's owner. It then
shuts GUIDE down and exits 0 when every dataset is complete. A job naming a task the image was not
built for fails at Register. Recording happens in `/scratch` (a volume, so a dataset that cannot
be delivered survives the container). Without `GUIDE_PLAN` the container waits for a master over
ROS 2; the `GUIDE_*` variables are listed at the top of `docker/runner/guide_container.py`.

## Writing a task

A task package, `block_bin` as the example:
```
guide_tasks/block_bin/
├── block_bin/
│   ├── scene.py              Scene(SceneOrchestrator): the task's hooks into the simulator
│   └── solve_task.py         loads config/recipes/Episode.yaml, runs it; the generate_demonstration service
├── config/
│   ├── recipes/
│   │   └── Episode.yaml      the GUIDE-EX tree: guide_ex's PickAndPlace with block_bin's overrides
│   ├── init.yaml             USD, robot, cameras, dataset features
│   ├── randomize.yaml        what is randomized each episode (+ the zone grid)
│   ├── reset.yaml            where everything goes on Reset
│   └── success.yaml          the success check
├── launch/
│   └── bringup.launch.py     the solver per scene (+ MoveIt under controller: moveit)
├── assets/
│   ├── block_bin.usd         the scene
│   └── RealSenseD455_Camera_Mount.usd
├── test/                     ament lint tests; test_dry_run.py: the tree on a fake robot
├── package.xml
└── setup.py
```

`config/init.yaml` describes the scene, one top-level key per concern:

| Key | What it holds |
|---|---|
| `usd_path` | The scene's USD, relative to the task's installed package, or `package://<pkg>/<path>` to reuse another package's (as `cube_stack` reuses `block_bin`'s) |
| `robots` | Per robot: its prim, the end effector and the base its pose is recorded in, and the home joint positions |
| `cameras` | Per camera: its prim, resolution, ROS topic, and which streams to record (`rgb`, `depth`, `instance`) |
| `dataset` | What a recording holds: fps, the recorded cameras, the tracked objects of the instance masks and their colours (`segmentation`: an `[r, g, b]` or a `<table>:<name>` looked up in a CSV such as `guide_core/config/segmentation_colors/ade20k.csv`; tab10 without it), and the joint state and command columns |
| `publish_camera_topics` | Whether the cameras are also published as ROS image topics (off while generating; needed by a live policy) |
| `camera_encoding` | The format of those topics: raw `rgb` or `rgb_h264` |
| `limits` | The scene's extent, `[[x_min, x_max], [y_min, y_max], [z_min, z_max]]`, used to place several scenes side by side |
| `origin` | The scene's offset: GUIDE places it at `-origin` (`block_bin`'s `[0, 0, -1]` lifts it one metre) |

The scene draws what the episode is about and tells GUIDE which prim a zoned request
places (`guide_tasks/block_bin/block_bin/scene.py`, trimmed):
```python
class Scene(SceneOrchestrator):
    colors = ["red", "yellow", "green", "blue"]
    sides = ["left", "right"]

    def randomize_preprocess(self, randomizer):
        # Seeded, recorded draws, made before the pose draws.
        self.c = randomizer.draw("color", Categorical(tuple(self.colors)))
        self.s = randomizer.draw("side", Categorical(tuple(self.sides)))
        self.task: str = f"Put the {self.c} block in the {self.s} bin."
        return randomizer

    def zone_target(self):
        c = getattr(self, "c", None)
        return f"/Scene_{self._scene_id}/blocks/{c}_block" if c else None
```

The solver runs a GUIDE-EX tree written as YAML recipes (the GUIDE-EX paper's section IV). A
node reads its inputs from the shared context (`dynamic_map`), takes fixed ones (`static_args`;
a mapping of `position` and/or `orientation` is a pose) and writes results back (`output_map`); a
`CompositeNode` runs its children in order on one layer of the procedure, checks a condition,
and swaps a failing child for its fallback. `ref:` names a leaf class (registered with `@node`)
or a recipe: guide_ex's library (the YAML files in `guide_ex/guide_ex/<level folder>/`, e.g. `subtasks/Pick.yaml`) or the task's own
`config/recipes/`; `overrides` swap nested nodes by their dot path.
`guide_ex/guide_ex/CATALOGUE.md` lists every leaf and library recipe with its inputs and
outputs (`python -m guide_ex.recipe catalogue` regenerates it).

block_bin's episode is the library's `PickAndPlace` with two of its nodes swapped
(`guide_tasks/block_bin/config/recipes/Episode.yaml`, the lift; the other override turns the
regrasp -90° instead of +90°):
```yaml
ref: PickAndPlace
overrides:
  # Lift 28 cm, not 20, before heading for the bin: 20 cm taught policies a lift too shallow to
  # clear the bin walls (their main failure mode).
  Pick.TransformCubeRetreatPose:
    ref: TransformPose
    alias: TransformCubeRetreatPose
    dynamic_map: {r_pose: cube_pose}
    static_args:
      l_pose: {position: [0.0, 0.0, 0.28]}
    output_map: {pose: cube_retreat_pose}
```

cube_stack writes its own subtasks on top of the library, e.g. the end of its pick
(`guide_tasks/cube_stack/config/recipes/StackPick.yaml`, trimmed):
```yaml
  - ref: CloseGripper            # a library preset: SetGripperState, 0.01 m per finger
  - ref: WaitForSeconds
    alias: CloseGripperSettle
    static_args: {seconds: 2.0}
  - ref: MoveToCartesianPose
    alias: LiftCube
    dynamic_map: {robot: robot, target_pose: over_cube_pose}
    static_args: {speed: 0.5, cartesian: true}
  - ref: IsPrimClashing
    alias: CheckHolding
    dynamic_map:
      robot: robot
      sim_namespace: sim_namespace
      scene_namespace: scene_namespace
      prim1_path: robot_prim
      prim2_path: top
    output_map: {has_collided: holding}
mode: condition
condition_expr: holding
false_branch: {ref: NodeException, alias: NotHolding}
```

The solver loads its top recipe with the values the recipes interpolate (`${robot.gripper_joint}`,
`${plan.tasks[0]}`, `${cube.edge}`, ...) and runs it (`guide_tasks/cube_stack/cube_stack/solve_task.py`,
trimmed):
```python
def load_recipe(name, robot, plan):
    """config/recipes/<name>.yaml as a GUIDE-EX tree, for this robot and plan."""
    recipes = recipes_dir()  # config/recipes: in the source tree, else in the installed share
    return load(recipes / f"{name}.yaml", values=recipe_values(robot, plan), search_paths=[recipes])

tree = load_recipe("Episode", robot, plan)
result = tree.execute(episode_context(robot, sim_namespace, scene_id, plan, path))
```
A recipe that names an unknown node, misses a value or breaks the layers fails at `load()`,
naming its file and the node. The reusable leaves live in `guide_ex/guide_ex/steps/` (motion,
gripper, scene queries) and `guide_ex/guide_ex/utility/` (poses, rotations, collections,
prompts, recording, waits).

### Zoned randomization

A task can partition its position-randomization region into a grid of square **zones**, so a
dataset can be stratified over the workspace instead of sampled uniformly — useful for
measuring where a policy fails, or for deliberately balancing coverage. Enable it in the
task's `config/randomize.yaml`. In the Replicator dialect (both shipped tasks), a `guide.zone`
node after the group randomizer tiles a named uniform position distribution; `block_bin`'s:

```yaml
    guide.zone:
      distribution: blocks_position     # region = that distribution's lower/upper
      path_pattern: '/blocks/[^/]+$'    # narrowed to the zone target per episode
      resolution: 0.1                   # 0.1 m cells -> 3 columns x 4 rows = 12 zones
```

In an instruction-list file, the grid goes on the position spec:

```yaml
position:
  value: [0.0, 0.0, 0.025]
  random:
    low: [-0.25, 0.0, 0.0]
    high: [0.25, 0.4, 0.0]
  grid:
    enabled: true
    resolution: 0.1     # 0.1 m cells -> 5 columns x 4 rows = 20 zones
```

Zones are numbered row-major, 0-indexed from the `(min-x, min-y)` corner of the region, in the
frame the region is given in (for both shipped tasks, the `/blocks` prim's). The scene chooses
*which* prim gets placed in the requested zone by overriding `zone_target()` (in `block_bin`,
the color-selected block; the other blocks stay free as disturbances). At most one grid
per scene.

The grid is inert unless a request asks for a zone, so a gridded task still generates ordinary
free demonstrations exactly as before. See [`docs/design/zoned-randomization.md`](docs/design/zoned-randomization.md)
for the full design.

## Recorded data

Each frame of a shipped task (10 fps, three cameras: `top`, `base`, `wrist`):

| Feature | Shape | Content |
|---|---|---|
| `observation.state` | 14 | `x y z rx ry rz` — the end effector relative to the robot's base (position in m, rotation vector in rad); `joint1.pos … joint7.pos`, `gripper.pos`. A task can list more keys: `<joint>.vel`, `<joint>.eff` (joint velocity, measured effort), `vx … wz` (TCP twist), `fx … tz` (TCP wrench), see `guide_core/guide_core/scene/extra_features.py` |
| `action` | 14 | `x y z rx ry rz` — the end-effector motion since the previous frame (`rx ry rz` a rotation vector); the extra keys above are copies of the measured value; `joint1.pos … gripper.pos` — the joint command |
| `observation.images.<camera>` | 480×640×3 | RGB (AV1) |
| `observation.images.<camera>_depth` | 480×640×1 | depth in millimetres (12-bit, log-quantized, HEVC) |
| `observation.images.<camera>_instance` | 480×640×3 | instance segmentation, one colour per tracked object (AV1) |
| `task` | per frame | the GUIDE-EX task under way |
| `language_persistent` | per frame | the procedure prompt; in `cube_stack` also the subtasks with their start times |

**Coordinates.** The base is the prim named by `robots.<name>.base_name` in the task's
`config/init.yaml` (`fr3_link0` for both FR3 tasks; the robot prim when unset), so the pose
is the same whichever scene recorded it. `dataset.cartesian_robots: [psm1, psm2]` records several
robots, each in its own base frame: their pose keys are `psm1.x … psm1.rz`, `psm2.x … psm2.rz`, and the
state and action go per robot (its joints `.pos`, `.vel`, `.eff`, then its pose). One robot (the old
`dataset.cartesian_velocity_robot: franka`, or the first robot with an end effector) keeps the bare
`x … rz`. A joint key whose robot is not named and that two robots share fails the registration;
`vx … wz` / `fx … tz` record one robot only.

Reading a dataset with LeRobot (the 12-bit depth videos need the `pyav` backend):
```python
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset

ds = LeRobotDataset("local/block_bin", root=Path.home() / "dataset/block_bin/dataset_0_0_<timestamp>",
                    video_backend="pyav")
frame = ds[0]
frame["observation.state"]              # 14 floats, names in ds.features["observation.state"]["names"]
frame["observation.images.top_depth"]   # 1×480×640, millimetres
frame["task"]                           # "Put the yellow block in the right bin."
```

Instance masks are stored lossily: map each pixel to the nearest colour of the legend in
`meta/guide_info.json` (`instance_colors`; with `dataset.segmentation`, `segmentation` also
gives each tracked object's path and colour source).

### Dataset metadata

Alongside the LeRobot files, GUIDE writes a reproducibility sidecar into `<dataset>/meta/`:

- `guide_info.json` — run-level constants: master seed, grid layout, curated scene config
  (robots, cameras, USD asset), the instance-colour legend, and provenance (ROS distro, Python
  and Isaac Sim versions, GUIDE commit).
- `guide_episodes.jsonl` — one line per *saved* episode: its seed, every drawn randomization
  value, the task string, target/goal prims, the zone and its cell bounds, the robot's starting
  joint configuration, and the main object's pose.

For an instruction-list `randomize.yaml`, feeding a stored record back as the randomization
injection (`SceneOrchestrator.randomize(inject=...)`) reproduces the scene verbatim. The
Replicator-dialect files of `block_bin` and `cube_stack` draw their poses inside Replicator,
which the injection does not reach.

## Troubleshooting

- **Nodes are not discovered on the same host** (`ros2 node list` / `rqt_graph` hang): if the
  loopback interface has no multicast, point every terminal at the bundled localhost Cyclone DDS config:
  ```bash
  export CYCLONEDDS_URI=file://$HOME/ros2_ws/install/guide_core/share/guide_core/config/cyclonedds_localhost.xml
  ```
- **`colcon build` fails in message generation** (`No module named 'em'`): another Python is ahead
  of 3.12 in `PATH`. Force the interpreter for CMake/rosidl:
  ```bash
  mkdir -p ~/.colcon
  printf 'build:\n  cmake-args:\n    - -DPython3_EXECUTABLE=/usr/bin/python3\n' > ~/.colcon/defaults.yaml
  ```
- **An edit has no effect:** the build is a copy install; rebuild the edited package
  (`colcon build --packages-select <package>`), config and assets included.
- **A running simulator's recording breaks when another GUIDE starts:** the recorder server
  takes `127.0.0.1:50050` and kills its holder. Use one simulator and add scenes instead.
- **Every camera image comes back empty:** `CUDA_DEVICE_ORDER` is set in the simulator's
  environment; unset it.
- **The environment drifted** (an install outside the lock): `pixi install --locked` in
  `~/ros2_ws/src/guide` restores it from `pixi.lock`.
- **Depth videos do not play in a browser or the Hugging Face viewer:** browsers cannot decode
  12-bit HEVC; read them with the `pyav` backend as above.
- Official docs: [Isaac Sim 6.0](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html) · [MoveIt 2](https://moveit.picknik.ai/main/index.html) · [LeRobot](https://github.com/huggingface/lerobot)

## Known gaps

- The MoveIt path is only half-wired. Both task bring-ups start MoveIt and pass `--controller moveit`
  when `init.yaml` says `moveit`, but `block_bin` runs the shared solver (`guide_ex.recipe.solve`),
  which accepts only `--controller oscbf`; only `cube_stack`'s own `solve_task` still takes `moveit`.
- A robot whose `init.yaml` entry omits `controller` gets `moveit` in `guide_core`
  (`SceneOrchestrator.create_robot_graphs`, `_cmd_simulator`) but `oscbf` in the bring-up
  launches and the solvers; both shipped tasks set `controller: oscbf` explicitly.
- `docker/Dockerfile` and `docker/entrypoint.sh` disagree with their own header comments; see
  [docker/README.md](docker/README.md#known-gaps).
- Per-component defects are listed in each component's README under *Known gaps*.

## Author

[András Makány](https://github.com/andras-makany) - PhD student at Obuda University

## Citation (BibTeX)
```
@INPROCEEDINGS{MakanyGalambos2025a,
  author={Makány, András and Galambos, Péter},
  booktitle={2025 IEEE 23rd Jubilee International Symposium on Intelligent Systems and Informatics (SISY)}, 
  title={A Framework for Generating Synthetic Expert Demonstrations in Digital Twin-based Robot Learning}, 
  year={2025},
  month={sep},
  pages={51--56},
  address={Subotica, Serbia},
  doi={10.1109/SISY67000.2025.11205394}
}

@INPROCEEDINGS{MakanyGalambos2026a,
  author={Makány, András and Galambos, Péter},
  booktitle={2026 IEEE 24th International Symposium on Intelligent Systems and Informatics (SISY)}, 
  title={GUIDE-EX: A Declarative Execution Architecture for Hierarchical Robotic Task Execution}, 
  year={2026},
  month={sep},
  pages={177--182},
  address={Pula, Croatia},
  doi={10.1109/SISY71351.2026.11738457}
}
```

## Acknowledgements

- Project no. 2024-1.2.3-HU-RIZONT-00069 has been implemented with the support provided by the Ministry of Culture and Innovation of Hungary from the National Research, Development and Innovation Fund, financed under the 2024-1.2.3-HU-RIZONT funding scheme.

- Supported by the 2024-2.1.1 University Research Scholarship Program of the Ministry for Culture and Innovation from the source of the National Research, Development and Innovation Fund.

- Project no. 2025-2.1.1-EKÖP-2025-00019-M-170 has been implemented with the support provided by the Ministry of Culture and Innovation of Hungary from the National Research, Development and Innovation Fund, financed under the 2025-2.1.1-EKÖP University Research Scholarship Programme (EKÖP) funding scheme.

- Project no. 2026-2.1.1-EKÖP-2026-00012-D-393 has been implemented with the support provided by the Ministry of Science and Technology of Hungary from the National Research, Development and Innovation Fund, financed under the 2026-2.1.1-EKÖP-2026-00012 University Research Scholarship Programme (EKÖP) funding scheme.

## License

This software is released under the GNU General Public License v3.0, see [LICENSE](./LICENSE).
