"""Record robot commands and the final RMF status of a patrol."""

# Observe the route, robot state and task status published over ROS 2.

import argparse
import json
from time import monotonic

import rclpy
from rmf_fleet_msgs.msg import PathRequest, RobotMode, RobotState
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=180)
    parser.add_argument("--record-poses", action="store_true",
                        help="Record timestamped robot poses for replay")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("stage2_patrol_observer")
    # Keep the summary log free of repeated events.
    requests = set()
    states = set()
    task_states = set()
    finished = None

    # **СВЯЗЬ МАРШРУТА И СОСТОЯНИЯ ПО ИМЕНИ РОБОТА И ID КОМАНДЫ**
    def path_received(msg):
        # task_id в PathRequest — ID команды движения для конкретного робота.
        key = (msg.robot_name, msg.task_id)
        if key in requests:
            return
        requests.add(key)
        waypoints = [(round(p.x, 3), round(p.y, 3), p.level_name)
                     for p in msg.path]
        print(f"PATH robot={msg.robot_name} command={msg.task_id} "
              f"waypoints={waypoints}", flush=True)

    def state_received(msg):
        if args.record_poses:
            location = msg.location
            timestamp = location.t.sec + location.t.nanosec / 1e9
            print(
                f"POSE {msg.name} {timestamp:.9f} "
                f"{location.x} {location.y} {location.yaw}",
                flush=True,
            )
        # Показываем только состояния команд, маршрут которых уже видели.
        if (msg.name, msg.task_id) not in requests:
            return
        key = (msg.name, msg.task_id, msg.mode.mode, len(msg.path))
        # Новая позиция сама по себе не создаёт строку. Журнал отмечает смену
        # режима или количества оставшихся точек у той же команды.
        if key in states:
            return
        states.add(key)
        mode = {
            RobotMode.MODE_IDLE: "IDLE",
            RobotMode.MODE_MOVING: "MOVING",
            RobotMode.MODE_CHARGING: "CHARGING",
        }.get(msg.mode.mode, msg.mode.mode)
        print(
            f"STATE robot={msg.name} command={msg.task_id} mode={mode} "
            f"remaining={len(msg.path)} "
            f"pose=({msg.location.x:.3f}, {msg.location.y:.3f}, "
            f"{msg.location.yaw:.3f})",
            flush=True,
        )

    # **ИТОГ ВСЕГО ПАТРУЛЯ ПО BOOKING.ID**
    def task_received(msg):
        nonlocal finished
        update = json.loads(msg.data)
        data = update.get("data", update)
        # The booking ID identifies the patrol across movement commands.
        task_id = data.get("booking", {}).get("id", "")
        status = data.get("status", "")
        if (not task_id.startswith("patrol")
                or (task_id, status) in task_states):
            return
        task_states.add((task_id, status))
        print(f"TASK id={task_id} status={status}", flush=True)
        if status in {"completed", "failed", "canceled", "killed"}:
            finished = status

    node.create_subscription(
        PathRequest, "robot_path_requests", path_received, 100)
    node.create_subscription(RobotState, "robot_state", state_received, 100)
    node.create_subscription(String, "task_state_update", task_received, 100)
    # Тайм-аут измеряется реальным монотонным временем, независимо от /clock.
    deadline = monotonic() + args.timeout
    try:
        while finished is None and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if finished != "completed":
            raise SystemExit(
                f"Patrol did not complete: {finished or 'timeout'}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
