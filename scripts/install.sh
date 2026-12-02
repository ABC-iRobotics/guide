#!/usr/bin/env bash
# GUIDE installer: README.md's "Prerequisites" and "Installation" steps, with questions up front,
# progress, a log, and steps that skip what is already done. Run it from a GUIDE checkout that sits
# at <workspace>/src/guide (clone it first: README.md, Installation step 1).
#
# The Docker image runs the README's bash blocks verbatim (docker/readme_steps.sh), and this script
# runs the Prerequisites block through that same helper; the Installation steps below mirror the
# README's. Change both together.
#
# usage: scripts/install.sh [-y] [--dry-run]
#   -y         take every default answer without asking (also when stdin is not a terminal)
#   --dry-run  ask the questions, then print the steps instead of running them
set -eo pipefail   # no -u: ROS setup scripts read unset variables

YES=0; DRY=0
for a in "$@"; do
  case "$a" in
    -y|--yes) YES=1 ;;
    --dry-run) DRY=1 ;;
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option: $a (try --help)"; exit 2 ;;
  esac
done
[ -t 0 ] || YES=1

GUIDE="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$(dirname "$GUIDE")"
WS="$(dirname "$SRC")"
LOG="$WS/log/guide_install_$(date +%Y%m%d_%H%M%S).log"
B=$'\e[1m'; G=$'\e[32m'; Y=$'\e[33m'; R=$'\e[31m'; N=$'\e[0m'
[ -t 1 ] || { B=; G=; Y=; R=; N=; }

say()  { printf '%s\n' "$*"; }
warn() { printf '%s\n' "${Y}! $*${N}"; }
die()  { printf '%s\n' "${R}x $*${N}"; exit 1; }

# ask "question" default(y|n) -> 0 for yes
ask() {
  local q="$1" d="$2" r hint="[y/N]"
  [ "$d" = y ] && hint="[Y/n]"
  if [ "$YES" = 1 ]; then say "  $q $hint ${d}"; [ "$d" = y ]; return; fi
  read -r -p "  $q $hint " r
  r="${r:-$d}"
  [[ "$r" =~ ^[Yy] ]]
}

# --- checks ------------------------------------------------------------------------------------------
say "${B}GUIDE installer${N}  workspace: $WS"
[ "$(basename "$SRC")" = src ] || die "the checkout must sit at <workspace>/src/guide (it is at $GUIDE)"
[ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy not found at /opt/ros/jazzy: install ros-base first (README.md, Prerequisites)"
grep -q 'VERSION_ID="24.04"' /etc/os-release 2>/dev/null || warn "not Ubuntu 24.04: GUIDE is only tested there"
command -v nvidia-smi >/dev/null || warn "nvidia-smi not found: Isaac Sim needs an NVIDIA GPU with a recent driver"

# --- questions (all optional parts, asked once, up front) --------------------------------------------
say ""; say "${B}Choices${N} (Enter takes the default)"
ask "Install the system packages with apt, rosdep and pixi (README Prerequisites; needs sudo)?" y && DO_APT=1 || DO_APT=0
ask "Also create the lerobot 0.6.1 environment (pixi env lr061, several GB)?" n && DO_LR061=1 || DO_LR061=0
DO_COLCON_CFG=0
[ -f ~/.colcon/defaults.yaml ] || { ask "Write ~/.colcon/defaults.yaml so CMake always uses /usr/bin/python3 (INSTALLATION.md §3)?" y && DO_COLCON_CFG=1; }
RC="$HOME/.$(basename "${SHELL:-bash}")rc"
DO_RC=0
grep -qs 'guide: Cyclone DDS' "$RC" || { ask "Add the ROS + Cyclone DDS settings GUIDE needs to $RC?" n && DO_RC=1; }
ask "Run the test suite at the end (a few minutes)?" n && DO_TEST=1 || DO_TEST=0

# --- steps -------------------------------------------------------------------------------------------
STEPS=()
[ "$DO_APT" = 1 ] && STEPS+=(apt)
STEPS+=(sources submodules pixi)
[ "$DO_COLCON_CFG" = 1 ] && STEPS+=(colcon_cfg)
STEPS+=(build)
[ "$DO_RC" = 1 ] && STEPS+=(rc)
[ "$DO_TEST" = 1 ] && STEPS+=(test)

clone() {  # clone <dir> <git clone args...>: skip a directory that is already there
  local dir="$1"; shift
  if [ -d "$SRC/$dir" ]; then echo "$dir: already there, skipped"; else git -C "$SRC" clone "$@" "$dir"; fi
}

step_apt() {
  sudo -v   # ask for the password now, not hidden behind the progress line
  bash "$GUIDE/docker/readme_steps.sh" "$GUIDE/README.md" Prerequisites
}
step_sources() {
  clone franka_description -b jazzy https://github.com/ABC-iRobotics/irob_franka_description.git
  clone topic_based_ros2_control https://github.com/PickNikRobotics/topic_based_ros2_control.git
}
step_submodules() {  # no --recursive: irob_lerobot_ros's nested lerobot stays uninitialised
  git -C "$GUIDE" submodule update --init \
    modules/irob_lerobot_ros modules/irob_franka_ros2 modules/pymoveit2 guide_motion/external/oscbf
}
step_pixi() {
  export PATH="$HOME/.pixi/bin:$PATH"
  command -v pixi >/dev/null || die "pixi not found: answer yes to the apt question, or install it (https://pixi.sh)"
  cd "$GUIDE" && pixi install --locked
  [ "$DO_LR061" = 0 ] || pixi install --locked -e lr061
}
step_colcon_cfg() {
  mkdir -p ~/.colcon
  printf 'build:\n  cmake-args:\n    - -DPython3_EXECUTABLE=/usr/bin/python3\n' > ~/.colcon/defaults.yaml
}
step_build() {
  source /opt/ros/jazzy/setup.bash
  cd "$WS" && colcon build
}
step_rc() {
  local ext=bash; [[ "$RC" == *zshrc ]] && ext=zsh
  cat >> "$RC" <<EOF

# guide: Cyclone DDS with the localhost config, and the workspace (scripts/install.sh)
source /opt/ros/jazzy/setup.$ext
source $WS/install/setup.$ext
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$WS/install/guide_core/share/guide_core/config/cyclonedds_localhost.xml
EOF
}
step_test() {  # INSTALLATION.md §7
  source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
  cd "$GUIDE" && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .pixi/envs/default/bin/python -m pytest -q \
    guide_core/test guide_ex/test guide_tasks/cube_stack/test guide_tasks/block_bin/test guide_motion/test \
    modules/irob_lerobot_ros/test \
    --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'
}

declare -A LABEL=(
  [apt]="system packages, rosdep, pixi (README Prerequisites)"
  [sources]="clone franka_description and topic_based_ros2_control"
  [submodules]="GUIDE submodules at their pinned commits"
  [pixi]="Python environment (pixi install --locked; first run downloads ~20 GB)"
  [colcon_cfg]="~/.colcon/defaults.yaml"
  [build]="colcon build"
  [rc]="ROS + Cyclone DDS settings in $RC"
  [test]="test suite"
)

say ""; say "${B}Plan${N} (log: $LOG)"
for i in "${!STEPS[@]}"; do say "  $((i + 1)). ${LABEL[${STEPS[$i]}]}"; done
if [ "$DRY" = 1 ]; then
  say ""; say "--dry-run: the steps would run these functions:"
  for s in "${STEPS[@]}"; do declare -f "step_$s"; done
  exit 0
fi
[ "$YES" = 1 ] || ask "Start?" y || exit 0
mkdir -p "$(dirname "$LOG")"

for i in "${!STEPS[@]}"; do
  s="${STEPS[$i]}"; tag="[$((i + 1))/${#STEPS[@]}] ${LABEL[$s]}"
  t0=$SECONDS
  if [ "$s" = apt ]; then   # sudo may prompt: run in the foreground, output to the log
    printf '%s ...\n' "$tag"; step_apt >>"$LOG" 2>&1 && rc=0 || rc=$?
  else
    ( "step_$s" ) >>"$LOG" 2>&1 & pid=$!
    while kill -0 "$pid" 2>/dev/null; do printf '\r%s ... %ds' "$tag" $((SECONDS - t0)); sleep 1; done
    wait "$pid" && rc=0 || rc=$?
  fi
  if [ "$rc" != 0 ]; then
    printf '\r%s ... %sfailed%s after %ds\n\n' "$tag" "$R" "$N" $((SECONDS - t0))
    tail -n 25 "$LOG"; say ""; die "step failed; full log: $LOG"
  fi
  printf '\r%s ... %sdone%s (%ds)\n' "$tag" "$G" "$N" $((SECONDS - t0))
done

say ""; say "${G}${B}GUIDE is installed.${N} Next (README.md, Usage):"
[ "$DO_RC" = 1 ] && say "  open a new shell (or: source $RC)" || say "  export RMW_IMPLEMENTATION and CYCLONEDDS_URI as in README.md, Usage"
say "  ros2 launch guide_core bringup.launch.py"
say "  ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene \"{path: 'block_bin', bringup: true}\""
