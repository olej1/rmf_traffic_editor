#!/usr/bin/env bash
set -euo pipefail

demo_dir=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(cd -- "$demo_dir/../.." && pwd)
cd "$repo"

site=${1:-}
case "$site" in
  office)
    fleet=tinyRobot
    robot_model=TinyRobot
    robots=(tinyRobot1 tinyRobot2)
    route=(coe pantry hardware_2 lounge)
    ;;
  clinic)
    fleet=deliveryRobot
    robot_model=DeliveryRobot
    robots=(deliveryRobot_1 deliveryRobot_2)
    route=(L1_left_treatment_1 L1_left_nurse_center L1_sub_waiting_area_2)
    ;;
  *)
    echo "Usage: bash examples/mujoco/run.sh {office|clinic}" >&2
    exit 2
    ;;
esac

host_image=rmf-mujoco-demo:jazzy
demo_image=ghcr.io/open-rmf/rmf/rmf_demos@sha256:8e365a36f7da964fa9cf4732f8d571a58c3b577a7a9316364dcb0ce64e20c534
docker image inspect "$host_image" >/dev/null
if ! docker image inspect "$demo_image" >/dev/null 2>&1; then
  docker pull --platform linux/amd64 "$demo_image"
fi

output="mujoco-demo/$site"
mkdir -p "$output/source-assets/OpenRobotics"
bridge="rmf-mujoco-$site-bridge-$$"
rmf="rmf-mujoco-$site-rmf-$$"
bridge_started=0
rmf_started=0
cleanup() {
  if ((rmf_started)); then
    docker logs "$rmf" > "$output/rmf.log" 2>&1 || true
    docker stop "$rmf" >/dev/null || true
  fi
  if ((bridge_started)); then docker stop "$bridge" >/dev/null || true; fi
}
trap cleanup EXIT

demo_workspace=/rmf_demos_ws/install
docker run --rm --platform linux/amd64 --entrypoint cat "$demo_image" \
  "$demo_workspace/rmf_demos_maps/share/rmf_demos_maps/$site/$site.building.yaml" \
  > "$output/$site.building.yaml"
if [[ "$site" == office ]]; then
  docker run --rm --platform linux/amd64 --entrypoint tar "$demo_image" \
    -C "$demo_workspace/rmf_demos_assets/share/rmf_demos_assets/models" \
    -chf - TeleportDispenser TeleportIngestor | tar -xf - -C "$output/source-assets/OpenRobotics"
fi

docker run --rm -d --name "$bridge" -v "$repo:/workspace" -w /workspace \
  "$host_image" sleep infinity >/dev/null
bridge_started=1

echo "Preparing and exporting $site"
docker exec "$bridge" python3 examples/mujoco/prepare_assets.py \
  "$output/$site.building.yaml" "$output/source-assets"
docker exec "$bridge" /ros_entrypoint.sh bash -ec '
  cd /tmp
  colcon build --base-paths /workspace/rmf_building_map_tools --packages-select rmf_building_map_tools
  source /tmp/install/setup.bash
  cd /workspace
  ros2 run rmf_building_map_tools building_map_generator mujoco "$1" "$2" "$3" --asset-dir "$4"
' _ "$output/$site.building.yaml" "$output/$site.xml" "$output/models" "$output/source-assets" \
  > "$output/export.log" 2>&1 || { tail -50 "$output/export.log"; exit 1; }

docker run --rm --platform linux/amd64 --entrypoint tar "$demo_image" \
  -C "$demo_workspace/rmf_fleet_msgs/share/rmf_fleet_msgs" -cf - msg srv package.xml | \
  docker exec -i "$bridge" /ros_entrypoint.sh bash examples/mujoco/stage2/build_message_overlay.sh

domain=$((50 + $$ % 100))
ros_env=(-e "ROS_DOMAIN_ID=$domain" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
dds_config=/workspace/examples/mujoco/stage2/fastdds_udp.xml
ros_env+=(-e "FASTRTPS_DEFAULT_PROFILES_FILE=$dds_config" -e "FASTDDS_DEFAULT_PROFILES_FILE=$dds_config")
docker exec "${ros_env[@]}" -e PYTHONPATH=/workspace/examples/mujoco \
  "$bridge" /ros_entrypoint.sh bash -ec '
    source /tmp/rmf-interface-overlay/install/local_setup.bash
    exec /opt/mujoco-venv/bin/python -u -m stage2.ros_bridge "$@"
  ' _ "$output/$site.xml" --building-map "$output/$site.building.yaml" \
  --fleet "$fleet" --robot-model "$robot_model" --robot "${robots[0]}" --robot "${robots[1]}" \
  > "$output/bridge.log" 2>&1 &
bridge_process=$!
for ((attempt=0; attempt<60; attempt++)); do
  if grep -q 'MuJoCo ready on L1' "$output/bridge.log"; then break; fi
  if ! kill -0 "$bridge_process" 2>/dev/null; then break; fi
  sleep 1
done
grep 'MuJoCo ready on L1' "$output/bridge.log" || { tail -30 "$output/bridge.log"; exit 1; }

docker run --rm -d --name "$rmf" --platform linux/amd64 \
  --network "container:$bridge" "${ros_env[@]}" \
  -v "$demo_dir/stage2:/workspace/examples/mujoco/stage2:ro" -w /tmp \
  "$demo_image" ros2 launch rmf_demos "$site.launch.xml" headless:=true use_sim_time:=true >/dev/null
rmf_started=1
for ((attempt=0; attempt<90; attempt++)); do
  registration=$(docker logs "$rmf" 2>&1 | awk '/Successfully added robot/ {print}')
  if [[ "$registration" == *"${robots[0]}"* && "$registration" == *"${robots[1]}"* ]]; then break; fi
  sleep 1
done
if [[ "$registration" != *"${robots[0]}"* || "$registration" != *"${robots[1]}"* ]]; then
  echo "The fleet did not register both robots. See $output/rmf.log." >&2
  exit 1
fi
printf '%s\n' "$registration"

docker exec "$rmf" /ros_entrypoint.sh python3 /workspace/examples/mujoco/stage2/observe_patrol.py \
  --timeout 480 --record-poses > "$output/patrol.log" 2>&1 &
observer=$!
sleep 2
docker exec "$rmf" /ros_entrypoint.sh ros2 run rmf_demos_tasks dispatch_patrol \
  -p "${route[@]}" -n 1 --use_sim_time | tee "$output/dispatch.log"
if ! wait "$observer"; then
  grep -v '^POSE ' "$output/patrol.log" | tail -20
  exit 1
fi
task_id=$(sed -nE "s/.*'id': '(patrol\.[^']+)'.*/\1/p" "$output/dispatch.log")
grep -Fx "TASK id=$task_id status=completed" "$output/patrol.log"
echo "Scene and logs in $output/"
