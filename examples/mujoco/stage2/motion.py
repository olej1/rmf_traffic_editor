"""Planar MuJoCo motion shared by the standalone probe and the ROS 2 node."""

# Суть: превратить целевую позу в скорости корпуса и передать их MuJoCo.
# Одна и та же модель движения используется в просмотрщике и в мосте ROS 2.

from dataclasses import dataclass
from math import atan2, cos, hypot, radians, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float  # Поворот вокруг вертикальной оси, в радианах.


class OfficeSimulation:
    """Keep the office scene and give selected robots X, Y and yaw joints."""

    def __init__(self, scene_path, robot_names):
        # **ИЗ СТАТИЧЕСКОЙ СЦЕНЫ В ПОДВИЖНУЮ МОДЕЛЬ**
        # Add the motion model to the MJCF in memory.
        scene_path = Path(scene_path).resolve()
        root = ET.parse(scene_path).getroot()
        # Loading XML from a string removes MuJoCo's scene directory.
        # Keep relative mesh and texture paths anchored to the scene file.
        for asset in root.findall('./asset/*[@file]'):
            asset.set('file', str(scene_path.parent / asset.get('file')))
        ET.SubElement(root, "option", timestep="0.02")
        world = root.find("worldbody")
        actuator = ET.SubElement(root, "actuator")
        # Суставы держат корпус в плоскости XY. Коллизии со стенами работают,
        # а контакт корпуса с площадкой отключён отдельной группой коллизий.
        floor_geoms = (
            world.findall("./body[@name='floor']/geom")
            + world.findall("./geom[@name='floor']")
        )
        for geom in floor_geoms:
            geom.attrib.update(contype="2", conaffinity="2")

        initial_angles = {}
        for name in robot_names:
            body = world.find(f"body[@name='{name}']")
            # Переносим начальный угол из XML в состояние сустава yaw.
            # Так оси поступательных суставов X и Y совпадают с осями карты.
            initial_angles[name] = float(body.attrib.pop("euler").split()[2])
            body.find(f"geom[@name='{name}_base']").set("mass", "3")
            body.find(f"geom[@name='{name}_front']").attrib.update(
                contype="0", conaffinity="0", mass="0.01"
            )
            # Два slide управляют смещением по X и Y, hinge задаёт вращение.
            # kv определяет, как сильно привод реагирует на ошибку скорости.
            for suffix, kind, axis, gain in (
                ("x", "slide", "1 0 0", "25"),
                ("y", "slide", "0 1 0", "25"),
                ("yaw", "hinge", "0 0 1", "1"),
            ):
                joint = f"{name}_{suffix}"
                ET.SubElement(body, "joint", name=joint, type=kind, axis=axis)
                ET.SubElement(actuator, "velocity",
                              name=joint, joint=joint, kv=gain)

        # model хранит описание сцены, data — текущее состояние симуляции.
        self.model = mujoco.MjModel.from_xml_string(
            ET.tostring(root, encoding="unicode"))
        self.data = mujoco.MjData(self.model)
        self.actuators = {}
        for name, yaw_degrees in initial_angles.items():
            self.data.joint(f"{name}_yaw").qpos[0] = radians(yaw_degrees)
            self.actuators[name] = [self.model.actuator(
                f"{name}_{axis}").id for axis in ("x", "y", "yaw")]
        mujoco.mj_forward(self.model, self.data)

    def pose(self, name):
        # Read the world pose and extract yaw from the body rotation.
        body = self.data.body(name)
        yaw = atan2(body.xmat[3], body.xmat[0])
        return Pose(float(body.xpos[0]), float(body.xpos[1]), yaw)

    # **КОНТРОЛЛЕР ДВИЖЕНИЯ: ПОЗА → СКОРОСТИ**
    def drive_toward(self, name, target, speed_limit=0.45):
        """Turn, drive toward a waypoint, then align to its final yaw."""
        pose = self.pose(name)
        dx = target.x - pose.x
        dy = target.y - pose.y
        distance = hypot(dx, dy)
        # Пока корпус далеко, смотрим в сторону точки. В пределах 2,5 см
        # доворачиваем на месте до целевого yaw, указанного в маршруте.
        at_position = distance <= 0.025
        desired_yaw = target.yaw if at_position else atan2(dy, dx)
        difference = desired_yaw - pose.yaw
        # Wrap the error to select the shorter turn.
        error = atan2(sin(difference), cos(difference))
        # **КРИТЕРИЙ ПРИБЫТИЯ: СОВПАЛИ И ПОЗИЦИЯ, И УГОЛ**
        if at_position and abs(error) <= 0.035:
            self.stop(name)
            return True

        # Drive after aligning to the waypoint and slow down near it.
        speed = 0.0
        if not at_position and abs(error) < 0.20:
            speed = min(speed_limit, distance * 2.0)
        turn = max(-0.9, min(0.9, error * 3.0))
        # Раскладываем скорость вперёд на проекции по осям карты.
        self.data.ctrl[self.actuators[name]] = (
            speed * cos(pose.yaw), speed * sin(pose.yaw), turn)
        return False

    def stop(self, name):
        self.data.ctrl[self.actuators[name]] = 0

    def step(self):
        # Один вызов продвигает физику на 0,02 секунды модельного времени.
        mujoco.mj_step(self.model, self.data)
