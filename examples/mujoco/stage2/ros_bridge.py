"""Run a MuJoCo scene using the fleet manager's ROS topics."""

# Суть: получить PathRequest от менеджера флота, двигать роботов в MuJoCo
# и возвращать их фактическое состояние через RobotState.

import argparse
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import rclpy
import yaml
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rmf_door_msgs.msg import DoorMode, DoorRequest, DoorState
from rmf_fleet_msgs.msg import Location, PathRequest, RobotMode, RobotState
from rosgraph_msgs.msg import Clock as ClockMessage

from stage2.motion import OfficeSimulation, Pose


@dataclass
class Command:
    # У каждого робота свой номер текущей команды и очередь оставшихся точек.
    # default_factory создаёт для каждого робота отдельную очередь.
    task_id: str = ""
    remaining: deque = field(default_factory=deque)


class MuJoCoBridge(Node):
    def __init__(self, scene, robots, doors, fleet, level, robot_model):
        super().__init__("office_mujoco_bridge")
        self.simulation = OfficeSimulation(scene, robots)
        self.commands = {name: Command() for name in robots}
        self.fleet = fleet
        self.level = level
        self.robot_model = robot_model
        # Receive routes and publish robot states and simulation time.
        self.states = self.create_publisher(RobotState, "robot_state", 100)
        self.clock_publisher = self.create_publisher(ClockMessage, "clock", 10)
        self.create_subscription(
            PathRequest, "robot_path_requests", self.receive_path, 100)
        self.door_modes = dict.fromkeys(doors, DoorMode.MODE_CLOSED)
        if self.door_modes:
            self.door_states = self.create_publisher(
                DoorState, "door_states", 10)
            self.create_subscription(
                DoorRequest, "door_requests", self.receive_door_request, 10)
        self.tick_number = 0
        # A steady timer can publish the initial simulation clock.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self.simulation.model.opt.timestep,
                          self.tick, clock=self.steady_clock)
        self.get_logger().info(
            f"MuJoCo ready on {self.level}: {', '.join(robots)}")

    # **ВХОД: ПРИНЯТЬ МАРШРУТ И СОХРАНИТЬ ЕГО ID**
    def receive_path(self, request):
        # Фильтруем чужие команды и повторы текущего ID, чтобы повторная
        # отправка запроса не сбрасывала уже пройденные точки.
        command = self.commands.get(request.robot_name)
        if (
            command is None
            or request.fleet_name != self.fleet
            or request.task_id == command.task_id
        ):
            return
        if any(location.level_name != self.level for location in request.path):
            self.get_logger().warning(
                f"Ignoring command {request.task_id} outside {self.level}")
            return

        # При маршруте из нескольких точек менеджер Office ставит первой
        # снимок исходной позы. Дальше идут цели, в том числе для остановки.
        targets = request.path[1:] if len(request.path) > 1 else request.path
        command.task_id = request.task_id
        command.remaining = deque(targets)
        self.get_logger().info(
            f"{request.robot_name} accepted {command.task_id} "
            f"with {len(targets)} target(s)"
        )

    def receive_door_request(self, request):
        # RMF expects acknowledgement of open and close requests.
        name = request.door_name
        mode = request.requested_mode.value
        if name in self.door_modes and mode in (
            DoorMode.MODE_OPEN, DoorMode.MODE_CLOSED
        ):
            if self.door_modes[name] != mode:
                self.door_modes[name] = mode
                status = "OPEN" if mode == DoorMode.MODE_OPEN else "CLOSED"
                self.get_logger().info(f"Virtual door {name}: {status}")

    # **ГЛАВНЫЙ ЦИКЛ: СКОРОСТИ → ШАГ MUJOCO → СООБЩЕНИЯ ROS 2**
    def tick(self):
        # Apply every velocity command before advancing the physics.
        for name, command in self.commands.items():
            if not command.remaining:
                self.simulation.stop(name)
                continue

            target = command.remaining[0]
            speed = 0.45
            if (
                target.obey_approach_speed_limit
                and target.approach_speed_limit > 0
            ):
                speed = min(speed, target.approach_speed_limit)
            if self.simulation.drive_toward(
                name, Pose(target.x, target.y, target.yaw), speed
            ):
                # Убираем первую точку только после достижения позиции и угла.
                command.remaining.popleft()
                if not command.remaining:
                    self.get_logger().info(
                        f"{name} reached command {command.task_id}")

        self.simulation.step()
        self.tick_number += 1
        stamp = Time(nanoseconds=round(
            self.simulation.data.time * 1_000_000_000)).to_msg()
        # Шаг в 0,02 с даёт /clock на 50 Гц, состояние роботов на 10 Гц,
        # а состояние дверей на 5 Гц по модельному времени.
        self.clock_publisher.publish(ClockMessage(clock=stamp))
        if self.tick_number % 5 == 0:
            for name, command in self.commands.items():
                self.publish_state(name, command, stamp)
        if self.tick_number % 10 == 0:
            # Mirror door states for RMF while the openings stay clear.
            for name, mode in self.door_modes.items():
                self.door_states.publish(DoorState(
                    door_time=stamp, door_name=name, current_mode=DoorMode(
                        value=mode)
                ))

    # **ВЫХОД: ФАКТИЧЕСКАЯ ПОЗА И ПОДТВЕРЖДЕНИЕ ПРИБЫТИЯ**
    def publish_state(self, name, command, stamp):
        # IDLE with an empty path acknowledges the command after arrival.
        pose = self.simulation.pose(name)
        state = RobotState()
        state.name = name
        state.model = self.robot_model
        state.task_id = command.task_id
        state.seq = self.tick_number // 5
        state.mode.mode = (RobotMode.MODE_MOVING if command.remaining
                           else RobotMode.MODE_IDLE)
        state.battery_percent = 100.0
        state.location = Location(
            t=stamp, x=pose.x, y=pose.y, yaw=pose.yaw, level_name=self.level)
        state.path = list(command.remaining)
        self.states.publish(state)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path, help="Path to the MJCF scene")
    parser.add_argument("--robot", action="append",
                        help="Robot name in the scene; repeat as needed")
    parser.add_argument("--office-doors", action="store_true",
                        help="Emulate the three Office door states")
    parser.add_argument("--building-map", type=Path,
                        help="Read door names from the selected map level")
    parser.add_argument("--fleet", default="tinyRobot",
                        help="Open-RMF fleet name")
    parser.add_argument("--level", default="L1",
                        help="Map level represented by the scene")
    parser.add_argument("--robot-model", default="TinyRobot",
                        help="RobotState model name")
    args = parser.parse_args()
    # Preserve the Office defaults for standalone runs.
    robots = tuple(dict.fromkeys(args.robot or ("tinyRobot1", "tinyRobot2")))
    doors = []
    if args.office_doors:
        doors.extend(("main_door", "coe_door", "hardware_door"))
    if args.building_map:
        with args.building_map.open() as file:
            building = yaml.safe_load(file)
        for _, _, params in building["levels"][args.level].get("doors", []):
            if "name" in params:
                doors.append(params["name"][1])
    rclpy.init()
    node = MuJoCoBridge(args.scene, robots, doors,
                        args.fleet, args.level, args.robot_model)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
