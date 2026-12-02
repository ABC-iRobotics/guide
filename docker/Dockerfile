# syntax=docker/dockerfile:1.7
# One GUIDE image per task, built from the guide repo root (the build context IS the checkout).
# Run the README Installation step 2 (git submodule update --init ...) first: submodules are build input.
#   docker build -f docker/Dockerfile --target test --build-arg TASK=cube_stack -t guide-cube_stack:test .
# TASK = the task's ROS package name. Stages: env (shared, heavy), builder, test, runtime (FROM env). See docker/README.md.

FROM ros:jazzy-ros-core@sha256:d0b8e70ceecc98a1d475c6b9ca96de9c90bf4e91e7163bf4c7543b794ff7d1f2 AS env
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    OMNI_KIT_ACCEPT_EULA=YES \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    PATH=/root/.pixi/bin:$PATH
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl psmisc iproute2 ros-jazzy-rmw-cyclonedds-cpp \
      libgl1 libglu1-mesa libvulkan1 libegl1 libxt6 libxrandr2 libxi6 libsm6 libice6 \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL https://pixi.sh/install.sh | bash
WORKDIR /root/ros2_ws/src/guide
# guide_motion is an editable path dependency: pixi needs its source. Nothing else enters env.
COPY pixi.toml pixi.lock ./
COPY guide_motion/ guide_motion/
RUN --mount=type=cache,target=/root/.cache/rattler pixi install --locked
# Registry extensions GUIDE enables (clash_detection's omni.physx.clashdetection*), baked into extscache, which Kit
# scans without its registry client, so a container fetches no extension at runtime.
RUN cd .pixi/envs/default/lib/python3.12/site-packages/isaacsim && ../../../../bin/python kit/kit_app.py \
      apps/isaacsim.exp.base.python.kit --allow-root --no-window --ext-precache-mode --enable isaacsim.util.clash_detection \
    && mv /root/.local/share/ov/data/exts/v2/omni.* extscache/ && rm -rf /root/.local/share/ov /root/.nvidia-omniverse \
    && ls extscache | grep -q '^omni.physx.clashdetection.core-'
# Bytecode once here (after the extensions above moved in), else every container compiles torch/lerobot/Isaac on
# start (lerobot import: 17 s cold, 5 s warm). A few vendored files don't parse; compileall skips them and exits 1.
RUN .pixi/envs/default/bin/python -m compileall -qq -j0 .pixi/envs/default/lib/python3.12/site-packages guide_motion || true

FROM env AS builder
ARG TASK
RUN test -n "$TASK" || { echo "--build-arg TASK=<package> is required"; exit 1; }
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git python3-colcon-common-extensions python3-rosdep \
    && rm -rf /var/lib/apt/lists/*
ADD https://github.com/ABC-iRobotics/irob_franka_description.git#db11772309ca9cef2f4b1318c49ea04f1a27e6e0 /root/ros2_ws/src/franka_description
ADD https://github.com/PickNikRobotics/topic_based_ros2_control.git#6bd8d55e1c4ad3188770fe5c8b93b942bcede4a2 /root/ros2_ws/src/topic_based_ros2_control
# rosdep's index before the checkout, so a code change doesn't refetch it.
RUN rosdep init && rosdep update
COPY . /root/ros2_ws/src/guide
RUN test -f modules/irob_franka_ros2/README.md || { echo "run: git submodule update --init modules/irob_lerobot_ros modules/irob_franka_ros2 modules/pymoveit2 guide_motion/external/oscbf (README Installation step 2)"; exit 1; }
WORKDIR /root/ros2_ws
RUN apt-get update \
    && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --merge-install --packages-up-to "$TASK"
# Exec-only apt packages of the built set: Task 2's runtime stage installs these. No --ignore-src, so
# ROS deps resolve to ros-jazzy-*; the set's own packages are skipped by name (they are installed from install/).
RUN names=$(colcon list --packages-up-to "$TASK" --names-only | tr '\n' ' ') \
    && paths=$(colcon list --packages-up-to "$TASK" --paths-only) \
    && source /opt/ros/jazzy/setup.bash \
    && rosdep install --simulate --reinstall -t exec --rosdistro jazzy --skip-keys "$names" --from-paths $paths \
       | awk '/apt-get install/ {print $NF}' | sort -u > /root/exec-deps.txt \
    && test -s /root/exec-deps.txt

FROM builder AS test
ARG TASK
ENV TASK=${TASK} GUIDE_TEST_TASKS=${TASK}
WORKDIR /root/ros2_ws/src/guide
# Runs guide_core, guide_ex, the task's tests and docker/runner. No GPU: Isaac is stubbed.
CMD ["bash", "-c", "source /root/ros2_ws/install/setup.bash && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /root/ros2_ws/src/guide/.pixi/envs/default/bin/python -m pytest -q guide_core/test guide_ex/test guide_tasks/${TASK}/test docker/runner --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'"]

# Compiler-free runtime: env + the task's exec-only apt packages + install/ + the runner. No build tools, build/ or log/.
FROM env AS runtime
COPY --from=builder /root/exec-deps.txt /tmp/
# libgomp1 libquadmath0 libhwloc15: Isaac's USD/RTX plugins link them; the builder only had them through gcc.
RUN apt-get update && xargs -a /tmp/exec-deps.txt apt-get install -y --no-install-recommends \
      libgomp1 libquadmath0 libhwloc15 \
    && { python3 -m compileall -qq /opt/ros/jazzy/lib/python3.12/site-packages || true; } && rm -rf /var/lib/apt/lists/* /tmp/exec-deps.txt
# ROS debs pull cmake in through their -dev dependencies (no compiler); nothing compiles at runtime.
COPY --from=builder /root/ros2_ws/install /root/ros2_ws/install
COPY docker/runner/guide_container.py /opt/guide/guide_container.py
COPY docker/entrypoint.sh /opt/guide/entrypoint.sh
# Task launches start their solver with ISAACSIM_PYTHON (their defaults point at host venvs).
ENV ISAACSIM_PYTHON=/root/ros2_ws/src/guide/.pixi/envs/default/bin/python
# Render on the first GPU the container was given (init.yaml's render_device is the dev host's); -e overrides.
ENV GUIDE_RENDER_DEVICE=cuda:0
# rclpy's cyclonedds loads the system OpenSSL 3.0 first, then the pixi python's _ssl (needs >= 3.3) fails to import,
# and with it huggingface_hub and LeRobotDataset: the recorder writes nothing. GUIDE imports ssl first, but the task
# solvers and this runner are other pixi pythons that load rclpy too. OpenSSL 3.x keeps 3.0's symbols.
ENV LD_PRELOAD="/root/ros2_ws/src/guide/.pixi/envs/default/lib/libssl.so.3 /root/ros2_ws/src/guide/.pixi/envs/default/lib/libcrypto.so.3"
ENTRYPOINT ["/opt/guide/entrypoint.sh"]
# Last: per-commit values, so they don't bust the cache of the layers above.
ARG TASK VERSION REVISION
LABEL org.opencontainers.image.title="guide-${TASK}" \
      org.opencontainers.image.version="${VERSION}" \
      org.opencontainers.image.revision="${REVISION}"
