# docker

> **Scope** - *For operators who record datasets in containers and for developers of the image.*
> One image per task: how it is built, how to run it, what the runner does with a plan, which
> environment variables matter, and the cache volume. Up: [root README](../README.md#docker).
> Across: [guide_core](../guide_core/README.md) (the simulator the container runs),
> [guide_tasks](../guide_tasks/README.md) (the tasks an image is built for).
> Source of truth: `docker/Dockerfile`, `docker/entrypoint.sh`, `docker/runner/guide_container.py`,
> `docker/mock/mock_sim.py`.

## Contents

- [Files](#files)
- [Host setup](#host-setup)
- [Build](#build)
- [Run](#run)
- [Cache volume](#cache-volume)
- [Runner](#runner)
- [Mock simulator](#mock-simulator)
- [Verified](#verified)
- [Known gaps](#known-gaps)

## Files

| Path | Contents |
|---|---|
| `Dockerfile` | Multi-stage build `env` -> `builder` -> `test`, and `runtime` from `env`, for one task (`--build-arg TASK=<package>`). |
| `entrypoint.sh` | Sources ROS 2 and the workspace, then runs the runner with the pixi `python`. |
| `runner/guide_container.py` | The container's process: starts GUIDE, registers a plan's tasks, delivers datasets. |
| `runner/test_guide_container.py` | The runner's tests (25, no GPU; GUIDE replaced by a stand-in). |
| `mock/mock_sim.py` | A stand-in GUIDE for communication tests: same namespace, services and topics, no Isaac. |

## Host setup

Once per GPU node, needs sudo: Docker Engine 26 or newer (the run command uses
`volume-subpath`), and the NVIDIA Container Toolkit as Docker's *default* runtime.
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

**Swarm** (deferred: the task images are run with `docker run`; this is the setup the runner's
`GUIDE_MASTER`/`GUIDE_DDS_NET` mode was written for). Once, on the manager node: the GPU-node
label, the private `guide-net` overlay that carries ROS 2, the `guide-egress` overlay for internet
access, and the S3 key as a swarm secret.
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

## Build

```mermaid
flowchart LR
    E["env<br/>ros:jazzy-ros-core + runtime libs + pixi env"] --> B["builder<br/>build tools, rosdep, colcon --packages-up-to TASK"] --> T["test<br/>pytest"]
    E --> R["runtime<br/>exec deps + install/ + runner"]
    B -. "install/, exec-deps.txt" .-> R
```

| Stage | Does |
|---|---|
| `env` | `FROM ros:jazzy-ros-core` pinned by digest. Runtime apt libs (GL/Vulkan/X, `rmw_cyclonedds_cpp`, `psmisc`, `iproute2`), pixi, then `pixi install --locked` from `pixi.toml`, `pixi.lock` and `guide_motion/` only (the rattler cache is a build cache mount). Bakes the registry extensions GUIDE enables (`omni.physx.clashdetection*`) into Isaac's `extscache`, then byte-compiles the environment. Shared by every task image built on the host. |
| `builder` | Build tools, `rosdep init && rosdep update`, the pinned `franka_description` and `topic_based_ros2_control` (BuildKit `ADD <git url>#<commit>`), the checkout, `rosdep install`, `colcon build --merge-install --packages-up-to $TASK`. Writes the exec-only apt dependencies of the built set to `/root/exec-deps.txt`. Fails fast if the submodules are not checked out. |
| `test` | `CMD` runs pytest over `guide_core/test`, `guide_ex/test`, `guide_tasks/$TASK/test` and `docker/runner`, without the lint tests. No GPU. |
| `runtime` | `FROM env`: the exec-dependency list (plus `libgomp1 libquadmath0 libhwloc15`, which Isaac's plugins link), `install/` from `builder`, the runner and `entrypoint.sh` in `/opt/guide`. No colcon, no `build/` or `log/`. OCI labels `title`, `version`, `revision` from the build args, set last so a new commit reuses the layers above. |

Build from a checkout of the task's branch (`task/<name>`; this branch builds `block_bin` and
`cube_stack`), with the submodules checked out first. `TASK` is the task's ROS package name; the
version comes from the task's tag (`peg_transfer/v2.15.3` -> `v2.15.3`), or is the short commit
when the branch has none.
```bash
git submodule update --init modules/irob_lerobot_ros modules/irob_franka_ros2 modules/pymoveit2 guide_motion/external/oscbf
TASK=peg_transfer
docker build -f docker/Dockerfile --target test --build-arg TASK=$TASK -t guide-$TASK:test . \
  && docker run --rm guide-$TASK:test
V=$(git describe --tags --always --match "$TASK/v*"); V=${V#*/}
docker build -f docker/Dockerfile --target runtime --build-arg TASK=$TASK \
  --build-arg VERSION=$V --build-arg REVISION=$(git rev-parse HEAD) -t guide-$TASK:$V .
```
The first build takes about an hour (Isaac Sim, torch and lerobot into the pixi environment); a
runtime image is about 44 GB (41 GiB). A change to GUIDE or the task rebuilds only `builder` and
the `runtime` layers after `env`. A change to `pixi.toml`, `pixi.lock` or `guide_motion/`
rebuilds `env`, about an hour again.

## Run

One simulator on a plan: record, deliver to a folder, exit.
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
The dataset lands in `~/dataset/peg_transfer/Sim_0/dataset_0_0_<time>/`, owned by the output
folder's owner. `--gpus '"device=N"'` picks the card; inside the container it is `cuda:0`, where
the image renders (`GUIDE_RENDER_DEVICE=cuda:0`; `-e GUIDE_RENDER_DEVICE=...` overrides it, and
`init.yaml`'s `render_device` is not used). The image's `init.yaml` is the branch's: mount another
over `/root/ros2_ws/install/share/guide_core/config/init.yaml` to change it.

The image runs everything it needs without compiling or fetching task code. Two things in it
exist only for the container's sake, both general:

- `LD_PRELOAD` of the pixi `libssl.so.3` and `libcrypto.so.3`. rclpy's cyclonedds loads the
  system OpenSSL 3.0 first; the pixi Python's `_ssl` needs 3.3, so without the preload
  `huggingface_hub` and `LeRobotDataset` fail to import and the recorder writes nothing. GUIDE
  itself imports `ssl` before rclpy (so the host is fixed too), but the task solvers and the runner
  are other pixi Pythons that load rclpy; the preload covers them. A recorder that cannot import
  `LeRobotDataset` prints `[SceneRecorder] ERROR: Failed to import LeRobotDataset` to the
  container log.
- `ISAACSIM_PYTHON` points the task bring-ups at the image's pixi Python (their default is the
  dev host's).

## Cache volume

Isaac downloads the scene assets and compiles shaders on first use. One named volume,
`guide-kit-cache`, mounted by subpath, keeps both between runs:

| Subpath | Mounted at | Holds |
|---|---|---|
| `cache` | `/root/.cache` | Kit's `ov` cache, `warp` kernels, `guide_motion` and `matplotlib` caches |
| `nv` | `/root/.nv` | the driver's CUDA `ComputeCache` |
| `kit` | `<pixi env>/lib/python3.12/site-packages/isaacsim/kit/cache` | `shadercache`, `nv_shadercache`, `ogn_generated`, `DerivedDataCache` (about 600 MB after one task) |
| `optix` | `/var/tmp/OptixCache_root` | the OptiX cache database |

The subdirectories must exist before the first `docker run` (the `mkdir` line above). A driver
update costs one re-warm, not a rebuild. Outside the volume a run writes only Kit's `data`/`logs`
and `~/.ros/log`, which go with the container.

## Runner

`runner/guide_container.py` is container glue only: GUIDE runs unchanged as `GUIDE --id N`.

| Variable | Default | Meaning |
|---|---|---|
| `GUIDE_SIM_ID` | `0` | simulator id: the `/Sim_<id>` namespace |
| `GUIDE_PLAN` | unset | plan file or `s3://` URL. Unset: slave mode, a master drives GUIDE over ROS 2 |
| `GUIDE_OUTPUT` | the plan's `output` | existing directory or `s3://bucket/prefix` for finished datasets; overrides the plan's |
| `GUIDE_MAX_SCENES` | one per job | scenes a plan may use; fewer than the jobs is an error |
| `GUIDE_MASTER` | unset | the master's name or address on `guide-net`: the DDS peer besides this container |
| `GUIDE_DDS_NET` | unset | `guide-net`'s subnet, e.g. `10.42.0.0/24`. Unset: DDS on localhost only (guide_core's `cyclonedds_localhost.xml`). Set: unicast discovery on the interface in that subnet, config written to the temp directory |
| `GUIDE_SCRATCH` | `/scratch` | recording directory (a volume, so an undeliverable dataset survives) |
| `GUIDE_CMD` | unset | replaces the GUIDE executable (mock, tests); `--id <n>` is appended |
| `ISAACSIM_PYTHON` | the image's pixi `python` | interpreter that runs guide_core's `GUIDE` executable and the task solvers |
| `GUIDE_RENDER_DEVICE` | `cuda:0` | read by GUIDE: the render GPU, over `init.yaml`'s `render_device` |
| `GUIDE_WS`, `GUIDE_PYTHON` | `/root/ros2_ws/install`, the pixi `python` | read by `entrypoint.sh` only |

### Plan

```yaml
output: /out                   # optional; GUIDE_OUTPUT overrides it
jobs:
  - {task: peg_transfer, zones: [], counts: [5]}
```

Each job needs `task` and `counts` (positive integers). In a task image `task` is the package the
image was built for; another name fails at Register (`... is neither an installed package nor a
directory`). `zones` follows `Demonstration`: `[]` free draws or `[-1]` every zone, both with
exactly one count; otherwise one count per distinct zone >= 0. The runner registers each task with
`bringup: true`, spreads the jobs over the allowed scenes (spare scenes go to the job with the most
episodes per scene), waits for the datasets and moves each to
`<output>/Sim_<id>/dataset_<sim>_<scene>_<time>/` (or uploads it to S3, then deletes the scratch
copy). It then shuts GUIDE down and exits 0 when every dataset is complete, 1 otherwise. In slave
mode it serves until GUIDE exits (a master's `/shutdown`, or SIGTERM).

A scene whose task launch dies (a solver crash) does not hang the run: GUIDE finalizes that
scene's dataset and announces it, and the runner stops waiting for the scene's service if the
scene was finalized before the service came up. The plan then ends with exit 1.

## Mock simulator

`mock/mock_sim.py --id N` serves `Register` (types: `RegisterScene`), `Scene_<i>/generate_demonstration`
(`Demonstration`) and `shutdown`, publishes `dataset_finalized` and a `clock` running at 10x real
time, all under `/Sim_<N>`. A request writes a minimal LeRobot-shaped dataset (`meta/info.json`,
`meta/guide_episodes.jsonl`, the mock's grid being two zones) after one second. Run it from a
checkout with `GUIDE_CMD="python docker/mock/mock_sim.py"` to test a master or the runner without a
GPU; the `runtime` image does not contain it.

## Verified

- `peg_transfer` (2026-12-02, task branch, RTX A2000, 512x512 cameras): 5 episodes in one
  container, dataset complete, exit 0. First episode 262-289 s from a cold cache volume, 59 s warm.
  Three further 1-episode runs checked the cache list with `docker diff`.
- `cube_stack` (2026-12-02, this branch): the `runtime` image builds (43.6 GB; no colcon, gcc,
  `build/` or `log/`; labels set). The `test` image: 642 passed, 1 failed,
  `test_solve_task.py::test_the_layers_are_guide_exs` (`KeyError: 'Regrasp'`), which fails the same
  outside Docker on this branch.

## Known gaps

- `block_bin` has no image built yet; Isaac's GPU path was only run for `peg_transfer`.
- Datasets recorded in a container have `guide_commit: null` in their provenance: the image has no
  `.git`.
- Two containers sharing `guide-kit-cache` at once, or images on different Isaac versions sharing
  it, are untested.
- The runtime image still contains `cmake`: ROS `-dev` packages in the exec list depend on it. It
  has no compiler, and nothing is built at runtime.
- Swarm services, the multi-node DDS mode and S3 delivery are not tested with the task images.
- `docker/secrets/` (the swarm S3 secret) is git-ignored and absent from the repository.
