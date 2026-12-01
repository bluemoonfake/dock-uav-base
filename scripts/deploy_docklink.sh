#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'HELP'
Usage:
  deploy_docklink.sh stage    DOCK_SSH UAV_SSH RELEASE [UAV_SETUP] [DOCK_BACKEND] [CLOCKS_SYNCED]
  deploy_docklink.sh activate DOCK_SSH UAV_SSH RELEASE
  deploy_docklink.sh rollback DOCK_SSH UAV_SSH RELEASE

DOCK_SSH and UAV_SSH are SSH destinations, for example user@dock-vpn.
UAV_SETUP is an absolute PX4 underlay setup.bash path on the UAV, or - to use
the bundled px4_msgs submodule (or the UAV's installed package if absent).
DOCK_BACKEND defaults to gpsd. Use ubx after checking the existing GPSD raw feed.
CLOCKS_SYNCED defaults to keep. Use true only after verifying both clocks.
Uses existing docklink-{dock,uav}-all.service units and their WorkingDirectory.
HELP
}

remote_worker() {
  set -euo pipefail
  local operation=$1 role=$2 release_id=$3
  shift 3
  local unit="docklink-$role-all.service" workspace service_user exec_start release package live lock state
  workspace=$(systemctl show "$unit" -p WorkingDirectory --value)
  service_user=$(systemctl show "$unit" -p User --value)
  exec_start=$(systemctl show "$unit" -p ExecStart --value)
  [[ $workspace = /* && $workspace != / && -d $workspace && -w $workspace &&
    $service_user == "$(id -un)" && -x $workspace/scripts/run_${role}_all.sh &&
    $exec_start == *"$workspace/scripts/run_${role}_all.sh"* ]] || {
    echo "$unit must use this SSH user and an existing DockLink WorkingDirectory" >&2
    return 1
  }
  package="docklink_${role}_cpp"
  live="$workspace/install"
  release="$workspace/.docklink-deploy/$release_id"
  lock="$workspace/.docklink-deploy/transaction"

  case "$operation" in
    stage)
      local underlay=$1 backend=$2 clocks=$3 original config
      local sources=("$release/src/docklink_interfaces" "$release/src/$package")
      [[ -f $live/setup.bash && -f /opt/ros/jazzy/setup.bash ]]
      if [[ -f $live/$package/share/$package/config/$role.yaml ]]; then
        original="$live/$package/share/$package/config/$role.yaml"
      else
        original="$live/share/$package/config/$role.yaml"
      fi
      [[ -f $original ]]
      mkdir -p "$workspace/.docklink-deploy"
      mkdir "$release"
      cat > "$release/source.tar.gz"
      tar -xzf "$release/source.tar.gz" -C "$release"
      sha256sum "$release/source.tar.gz" | cut -d' ' -f1 > "$release/bundle.sha256"

      set +u
      # shellcheck source=/dev/null
      source /opt/ros/jazzy/setup.bash
      if [[ $role == uav && $underlay != - ]]; then
        [[ $underlay == /* && -f $underlay ]]
        # shellcheck source=/dev/null
        source "$underlay"
      fi
      set -u
      command -v colcon >/dev/null
      if [[ $role == uav ]]; then
        if [[ $underlay == - && -f $release/src/external/px4_msgs/package.xml ]]; then
          sources+=("$release/src/external/px4_msgs")
        elif ! ros2 pkg prefix px4_msgs >/dev/null; then
          echo "Initialize the px4_msgs submodule or supply a PX4 underlay on the UAV" >&2
          return 1
        fi
      fi

      config="$release/src/$package/config/$role.yaml"
      python3 - "$original" "$config" "$role" "$backend" "$clocks" "$release" <<'PY'
from pathlib import Path
import sys
import yaml

original, config, role, backend, clocks, release = sys.argv[1:]
path = Path(config)
merged = yaml.safe_load(path.read_text())
deployed = yaml.safe_load(Path(original).read_text())
for node, settings in deployed.items():
    if 'ros__parameters' in settings:
        merged.setdefault(node, {}).setdefault('ros__parameters', {}).update(
            settings['ros__parameters'])
    else:
        merged[node] = settings

if role == 'dock':
    launch = merged['dock_gnss_launch']['ros__parameters']
    launch['gnss_backend'] = backend
    if backend == 'ubx':
        launch['ubx_python'] = f'{release}/gnss-venv/bin/python'
        gpsd = merged['dock_gpsd_bridge_node']['ros__parameters']
        ubx = merged['dock_ubx_bridge_node']['ros__parameters']
        deployed_ubx = deployed.get('dock_ubx_bridge_node', {}).get('ros__parameters', {})
        for key in ('dock_id', 'gps_raw_topic', 'gpsd_host', 'gpsd_port', 'frame_id'):
            if key in gpsd and key not in deployed_ubx:
                ubx[key] = gpsd[key]
elif clocks != 'keep':
    merged['uav_core_node']['ros__parameters']['gnss_clocks_synchronized'] = clocks == 'true'

path.write_text(yaml.safe_dump(merged, sort_keys=False))
PY
      if [[ $role == dock && $backend == ubx ]]; then
        /usr/bin/python3 -m venv --system-site-packages "$release/gnss-venv"
        "$release/gnss-venv/bin/python" -m pip install           -r "$release/src/$package/config/ubx-requirements.txt"
      fi
      cd "$release"
      colcon --log-base "$release/log" build --packages-up-to "$package" --executor sequential \
        --base-paths "${sources[@]}" --build-base "$release/build" --install-base "$release/install"
      [[ -f $release/install/setup.bash ]]
      touch "$release/staged"
      printf 'Staged %s on %s at %s\n' "$release_id" "$role" "$release"
      ;;
    lock | recover-lock)
      [[ -f $release/staged ]]
      if [[ $operation != recover-lock || $(readlink "$lock" || :) != "$release_id" ]]; then
        ln -sT "$release_id" "$lock"
      fi
      ;;
    unlock)
      [[ $(readlink "$lock" || :) == "$release_id" ]]
      unlink "$lock"
      ;;
    check-activate | check-rollback)
      [[ -f $release/staged ]]
      sudo -n -l "$(command -v systemctl)" stop "$unit" >/dev/null
      sudo -n -l "$(command -v systemctl)" start "$unit" >/dev/null
      if [[ $operation == check-activate ]]; then
        [[ -f $live/setup.bash && ! -e $release/previous-install &&
          ! -L $release/previous-install && $(readlink "$live" || :) != "$release/install" ]]
        systemctl is-active --quiet "$unit"
        cat "$release/bundle.sha256"
      elif [[ -e $release/previous-install || -L $release/previous-install ]]; then
        [[ $(readlink "$live" || :) == "$release/install" || ( ! -e $live && ! -L $live ) ]]
      else
        [[ -f $live/setup.bash && $(readlink "$live" || :) != "$release/install" ]]
      fi
      ;;
    stop | start)
      sudo -n systemctl "$operation" "$unit"
      ;;
    switch)
      [[ -f $release/staged && -f $live/setup.bash &&
        ! -e $release/previous-install && ! -L $release/previous-install ]]
      state=$(systemctl show "$unit" -p ActiveState --value)
      [[ $state == inactive || $state == failed ]]
      ln -s "$release/install" "$release/next-install"
      mv -T "$live" "$release/previous-install"
      mv -T "$release/next-install" "$live"
      ;;
    restore)
      state=$(systemctl show "$unit" -p ActiveState --value)
      [[ $state == inactive || $state == failed ]]
      if [[ -e $release/previous-install || -L $release/previous-install ]]; then
        if [[ $(readlink "$live" || :) == "$release/install" ]]; then
          unlink "$live"
        fi
        [[ ! -e $live && ! -L $live ]]
        mv -T "$release/previous-install" "$live"
      fi
      if [[ $(readlink "$release/next-install" || :) == "$release/install" ]]; then
        unlink "$release/next-install"
      fi
      [[ -f $live/setup.bash ]]
      ;;
    active)
      systemctl is-active --quiet "$unit"
      ;;
    health)
      local pid entry topic result
      pid=$(systemctl show "$unit" -p MainPID --value)
      [[ $pid =~ ^[1-9][0-9]*$ && -r /proc/$pid/environ ]]
      export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
      unset ROS_LOCALHOST_ONLY
      while IFS= read -r -d '' entry; do
        case "$entry" in
          ROS_DOMAIN_ID=* | ROS_AUTOMATIC_DISCOVERY_RANGE=* | ROS_STATIC_PEERS=* | \
          RMW_IMPLEMENTATION=* | CYCLONEDDS_URI=* | FASTRTPS_DEFAULT_PROFILES_FILE=* | \
          FASTDDS_DEFAULT_PROFILES_FILE=*)
            export "${entry%%=*}=${entry#*=}"
            ;;
        esac
      done < "/proc/$pid/environ"

      set +u
      # shellcheck source=/dev/null
      source /opt/ros/jazzy/setup.bash
      # shellcheck source=/dev/null
      source "$live/setup.bash"
      set -u
      topic=$(python3 - "$release/src/$package/config/$role.yaml" <<'PY'
import sys
import yaml
with open(sys.argv[1]) as stream:
    print(yaml.safe_load(stream)['uav_core_node']['ros__parameters']['target_gnss_topic'])
PY
)
      result=$(timeout 25s ros2 topic echo "$topic" docklink_interfaces/msg/LinkGps         --once --field interface_version --qos-reliability best_effort)
      grep -qx '2' <<< "$result"
      ;;
    *) return 2 ;;
  esac
}

remote() {
  local destination=$1 operation=$2 role=$3 worker command
  shift 3
  worker="$(declare -f remote_worker)"$'\n''remote_worker "$@"'
  printf -v command '%q ' bash -c "$worker" -- "$operation" "$role" "$release" "$@"
  ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=5 \
    -o ServerAliveCountMax=3 -- "$destination" "$command"
}

unlock_pair() {
  local failed=0
  remote "$dock" unlock dock || failed=1
  remote "$uav" unlock uav || failed=1
  return "$failed"
}

rollback_pair() {
  remote "$dock" check-rollback dock &&
    remote "$uav" check-rollback uav &&
    remote "$uav" stop uav &&
    remote "$dock" stop dock &&
    remote "$dock" restore dock &&
    remote "$uav" restore uav &&
    remote "$dock" start dock &&
    remote "$uav" start uav &&
    remote "$dock" active dock &&
    remote "$uav" active uav
}

main() {
  if [[ ${1:-} == -h || ${1:-} == --help || $# == 0 ]]; then
    usage
    return
  fi
  if (( $# < 4 )); then
    usage >&2
    return 2
  fi
  local operation=$1 dock=$2 uav=$3 release=$4
  shift 4
  local ssh_destination='^[a-zA-Z0-9_][a-zA-Z0-9_.@:-]*$'
  if [[ ! $dock =~ $ssh_destination || ! $uav =~ $ssh_destination || $dock == "$uav" ||
    ! $release =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]{0,63}$ || $release == transaction ]]; then
    echo 'Invalid SSH destination or release ID' >&2
    return 2
  fi
  local root archive first_hash second_hash
  if [[ $operation == activate || $operation == rollback ]]; then
    (( $# == 0 )) || { usage >&2; return 2; }
    local controller_lock
    controller_lock=$(printf '%s\n' "$dock" "$uav" | sha256sum | cut -d' ' -f1)
    mkdir -p "${XDG_RUNTIME_DIR:-$HOME/.cache}"
    exec 9>"${XDG_RUNTIME_DIR:-$HOME/.cache}/docklink-deploy-$controller_lock.lock"
    flock -n 9 || { echo 'Another deployment command is running for these hosts' >&2; return 1; }
  fi
  case "$operation" in
    stage)
      local underlay=${1:--} backend=${2:-gpsd} clocks=${3:-keep}
      if (( $# > 3 )) || [[ $underlay != - && $underlay != /* ]] ||
        [[ $backend != gpsd && $backend != ubx ]] ||
        [[ $clocks != keep && $clocks != true && $clocks != false ]]; then
        usage >&2
        return 2
      fi
      root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
      (
        sources=(src/docklink_interfaces src/docklink_dock_cpp src/docklink_uav_cpp)
        px4_path=src/external/px4_msgs
        if [[ $underlay == - && -f $root/$px4_path/package.xml ]]; then
          pin=$(git -C "$root" rev-parse ":$px4_path")
          if [[ $(git -C "$root/$px4_path" rev-parse HEAD) != "$pin" ||
            -n $(git -C "$root/$px4_path" status --porcelain) ]]; then
            echo "The px4_msgs submodule must be clean and at the recorded commit" >&2
            return 1
          fi
          sources+=("$px4_path")
        fi
        archive=$(mktemp)
        trap 'rm -f -- "$archive"' EXIT
        tar -czf "$archive" -C "$root" --exclude='.git' --exclude='__pycache__' "${sources[@]}"
        remote "$dock" stage dock - "$backend" keep < "$archive"
        remote "$uav" stage uav "$underlay" "$backend" "$clocks" < "$archive"
      )
      printf 'Both hosts staged %s. Activate during the maintenance window.\n' "$release"
      ;;
    activate)
      remote "$dock" lock dock
      if ! remote "$uav" lock uav; then
        remote "$dock" unlock dock || :
        return 1
      fi
      if ! first_hash=$(remote "$dock" check-activate dock) ||
        ! second_hash=$(remote "$uav" check-activate uav) ||
        [[ ! $first_hash =~ ^[a-f0-9]{64}$ || $first_hash != "$second_hash" ]]; then
        echo 'Activation preflight failed or source bundles differ.' >&2
        unlock_pair || :
        return 1
      fi
      if remote "$uav" stop uav &&
        remote "$dock" stop dock &&
        remote "$dock" switch dock &&
        remote "$uav" switch uav &&
        remote "$dock" start dock &&
        remote "$uav" start uav &&
        remote "$uav" health uav &&
        remote "$dock" active dock &&
        remote "$uav" active uav; then
        unlock_pair || echo 'Release started. A transaction lock needs attention.' >&2
        printf 'Release %s active on both hosts. UAV received LinkGps v2.\n' "$release"
      else
        echo 'Activation verification failed. Restoring both hosts.' >&2
        if rollback_pair; then
          unlock_pair || echo 'Previous release restored. A transaction lock needs attention.' >&2
        else
          echo "Restore interrupted. Reconnect both hosts and rerun rollback for $release." >&2
        fi
        return 1
      fi
      ;;
    rollback)
      remote "$dock" check-rollback dock
      remote "$uav" check-rollback uav
      remote "$dock" recover-lock dock
      if ! remote "$uav" recover-lock uav; then
        echo "Rollback lock on UAV unavailable. Check both hosts and retry for $release." >&2
        return 1
      fi
      rollback_pair
      unlock_pair || echo 'Previous release restored. A transaction lock needs attention.' >&2
      printf 'Previous install restored on both hosts for %s.\n' "$release"
      ;;
    *) usage >&2; return 2 ;;
  esac
}

main "$@"
