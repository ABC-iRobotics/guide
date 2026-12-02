# docker

> **Scope** - *For operators who run GUIDE in containers and for developers of the image.* What
> the Dockerfile builds, how a container starts, which environment variables the runner reads,
> and what the mock simulator is for. The host setup (Docker, NVIDIA Container Toolkit, Swarm) and
> the run commands are in the [root README](../README.md#docker); this page is the file reference.
> Source of truth: `docker/Dockerfile`, `docker/entrypoint.sh`, `docker/readme_steps.sh`,
> `docker/runner/guide_container.py`, `docker/mock/mock_sim.py`.

## Files

| Path | Contents |
|---|---|
| `Dockerfile` | Multi-stage build `base` -> `build` -> `test` from the repository root. |
| `readme_steps.sh` | Runs the `bash` blocks of one root-README section verbatim; the image build is the install test. |
| `entrypoint.sh` | Sources ROS 2 and the workspace, then runs the runner. |
| `runner/guide_container.py` | The container's process: starts GUIDE, registers a plan's tasks, delivers datasets. |
| `runner/test_guide_container.py` | The runner's tests (18 tests; no GPU, GUIDE replaced by a stand-in). |
| `mock/mock_sim.py` | A stand-in GUIDE for communication tests: same namespace, services and topics, no Isaac. |

## Build

```mermaid
flowchart LR
    B["base<br/>ros:jazzy-ros-base + Prerequisites"] --> U["build<br/>checkout + Installation"] --> T["test<br/>pytest"]
```

| Stage | Does |
|---|---|
| `base` | `FROM ros:jazzy-ros-base`; sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `OMNI_KIT_ACCEPT_EULA=YES`, `NVIDIA_VISIBLE_DEVICES=all`, `NVIDIA_DRIVER_CAPABILITIES=all`; runs the root README's `## Prerequisites` bash block. |
| `build` | copies the checkout to `/root/ros2_ws/src/guide` and runs the root README's `## Installation` bash block (the `git clone` of GUIDE itself is filtered out). The pixi cache is a build cache mount, never in the image. |
| `test` | `CMD` runs pytest over `guide_core/test`, `guide_ex/test`, `guide_tasks/cube_stack/test` and `docker/runner`, without the lint tests. |

```bash
docker build -f docker/Dockerfile --target build -t guide:build .
docker build -f docker/Dockerfile --target test  -t guide:test  . && docker run --rm guide:test
```

A failing build is a documentation bug: the root `README.md` (and `INSTALLATION.md`) is
changed, not the Dockerfile. `readme_steps.sh README.md <Section>` prints and runs the section's
`bash` blocks; `DRY_RUN=1` only prints them.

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
| `GUIDE_CMD` | unset | replaces the GUIDE executable (the mock image, tests); `--id <n>` is appended |
| `ISAACSIM_PYTHON` | the runner's interpreter | interpreter that runs guide_core's `GUIDE` executable |
| `GUIDE_WS`, `GUIDE_PYTHON` | `/root/ros2_ws/install`, the pixi `python` | read by `entrypoint.sh` only |

### Plan

```yaml
output: /out                   # optional; GUIDE_OUTPUT overrides it
jobs:
  - {task: block_bin, zones: [], counts: [5]}
```

Each job needs `task` (a package name, a directory or an `s3://` bundle) and `counts`
(positive integers). `zones` follows `Demonstration`: `[]` free draws or `[-1]` every zone, both
with exactly one count; otherwise one count per distinct zone >= 0. The runner registers each task
with `bringup: true`, spreads the jobs over the allowed scenes (spare scenes go to the job with
the most episodes per scene), waits for the datasets and moves each to
`<output>/Sim_<id>/dataset_<sim>_<scene>_<time>/` (or uploads it to S3, then deletes the scratch
copy). It then shuts GUIDE down and exits 0 when every dataset is complete, 1 otherwise. In slave
mode it serves until GUIDE exits (a master's `/shutdown`, or SIGTERM).

## Mock simulator

`mock/mock_sim.py --id N` serves `Register` (types: `RegisterScene`), `Scene_<i>/generate_demonstration`
(`Demonstration`) and `shutdown`, publishes `dataset_finalized` and a `clock` running at 10x real
time, all under `/Sim_<N>`. A request writes a minimal LeRobot-shaped dataset (`meta/info.json`,
`meta/guide_episodes.jsonl`, the mock's grid being two zones) after one second. Use it with
`GUIDE_CMD="python docker/mock/mock_sim.py"` to test a master or the runner without a GPU.

## Known gaps

- The header comment of `Dockerfile` lists `--target deploy` (`guide:deploy`) and
  `--target mock` (`guide:mock`), but the file defines only `base`, `build` and `test`.
- `entrypoint.sh` runs `/opt/guide/guide_container.py`, but no `Dockerfile` stage copies the
  runner there. The root README starts the runner by its path in the checkout instead.
- `docker/secrets/` (the swarm S3 secret, see the root README) is git-ignored and absent from the
  repository.
