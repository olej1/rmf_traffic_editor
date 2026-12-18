"""Export the reference floor of a drawing-based map as MuJoCo MJCF."""

import math
from xml.etree import ElementTree as ET

from shapely.geometry import Polygon
from shapely.ops import unary_union

from .coordinate_system import CoordinateSystem
from .mujoco_assets import FurnitureAssets


def make_mujoco_scene(building, asset_dir=None, model_dir=None, output=None):
    if building.coordinate_system != CoordinateSystem.reference_image:
        raise ValueError('MuJoCo export requires reference_image coordinates')
    level = building.ref_level
    if not level.meas or any(
        measurement.params['distance'].value <= 0
        for measurement in level.meas
    ) or not math.isfinite(level.transform.scale):
        raise ValueError(
            'the reference floor needs valid distance measurements')

    model = ET.Element('mujoco', model=f'{building.name}_{level.name}')
    ET.SubElement(model, 'compiler', angle='degree')
    asset_definitions = ET.SubElement(model, 'asset')
    if asset_dir is not None:
        assets = FurnitureAssets(
            asset_definitions, asset_dir, model_dir, output.parent,
        )
    world = ET.SubElement(model, 'worldbody')
    add_floor(asset_definitions, world, level)
    add_walls(world, level)
    add_robots(world, level)
    if asset_dir is not None:
        assets.add_models(world, level)
    ET.indent(model, space='  ')
    return ET.ElementTree(model)


def add_floor(assets, world, level):
    if not level.floors:
        raise ValueError(
            'the reference floor needs at least one floor polygon')

    vertices = level.transformed_vertices
    holes = unary_union(
        [Polygon([vertices[index].xy() for index in hole.vertex_indices])
         for hole in level.holes]
        + [Polygon(points) for points in level.lift_vert_lists.values()]
    )
    floor_body = ET.SubElement(world, 'body', name='floor')
    for number, floor in enumerate(level.floors):
        polygon = Polygon([vertices[index].xy()
                          for index in floor.vertex_indices])
        if not polygon.is_valid or polygon.area <= 0:
            raise ValueError(
                f'floor polygon {number} must be valid with positive area')
        floor.polygon = polygon.difference(holes)
        triangles = []
        floor.triangulate_polygon(floor.polygon, triangles)
        for index, triangle in enumerate(triangles):
            name = f'floor_{number:02d}_{index:03d}'
            add_floor_prism(assets, floor_body, name,
                            triangle, floor.thickness)
    if len(floor_body) == 0:
        raise ValueError('the floor contours contain no surface after cutouts')


def add_floor_prism(assets, floor, name, triangle, thickness):
    # Each convex prism keeps collision geometry within the original contour.
    points = list(triangle.exterior.coords)[:3]
    vertices = ' '.join(
        f'{x:.12g} {y:.12g} {z:.12g}'
        for z in (0, -thickness) for x, y in points
    )
    ET.SubElement(
        assets, 'mesh', name=name, vertex=vertices,
        face='0 1 2 3 5 4 0 3 4 0 4 1 1 4 5 1 5 2 2 5 3 2 3 0',
    )
    ET.SubElement(
        floor, 'geom', name=name, type='mesh', mesh=name,
        rgba='0.35 0.40 0.45 1',
    )


def add_walls(world, level):
    # The map parser already converted vertices to metres and flipped Y.
    vertices = level.transformed_vertices
    wall_height = 2.50
    wall_thickness = 0.15
    for number, wall in enumerate(level.walls):
        ax, ay = vertices[wall.start_idx].xy()
        bx, by = vertices[wall.end_idx].xy()
        length = math.hypot(bx - ax, by - ay)
        if length <= 0:
            raise ValueError(f'wall {number} has zero length')
        heading = math.degrees(level.edge_heading(wall))
        center_x = (ax + bx) / 2
        center_y = (ay + by) / 2
        # MJCF boxes are positioned at the centre and use half-sizes.
        ET.SubElement(
            world, 'geom', name=f'wall_{number:02d}', type='box',
            pos=f'{center_x:.6f} {center_y:.6f} {wall_height / 2:.6f}',
            size=(f'{length / 2:.6f} {wall_thickness / 2:.6f} '
                  f'{wall_height / 2:.6f}'),
            euler=f'0 0 {heading:.6f}', rgba='0.85 0.82 0.72 1',
        )


def add_robots(world, level):
    names = set()
    for index, vertex in enumerate(level.transformed_vertices):
        if 'spawn_robot_type' not in vertex.params:
            continue

        spawn_name = vertex.params.get('spawn_robot_name')
        if spawn_name is None or not spawn_name.value:
            raise ValueError(f'robot spawn at vertex {index} has no name')
        name = spawn_name.value
        if name in names:
            raise ValueError(f'duplicate robot spawn name: {name}')
        names.add(name)

        # Use the first connected lane, as the Gazebo generator does.
        yaw = 0.0
        for lane in level.lanes:
            if index in (lane.start_idx, lane.end_idx):
                yaw = math.degrees(level.edge_heading(lane))
                if lane.orientation() == 'backward':
                    yaw += 180
                break

        robot = ET.SubElement(
            world, 'body', name=name, pos=f'{vertex.x:.6f} {vertex.y:.6f} 0',
            euler=f'0 0 {yaw:.6f}',
        )
        ET.SubElement(
            robot, 'geom', name=f'{name}_base', type='cylinder',
            pos='0 0 0.12', size='0.20 0.12', rgba='0.15 0.55 0.90 1',
        )
        ET.SubElement(
            robot, 'geom', name=f'{name}_front', type='box',
            pos='0.13 0 0.25', size='0.04 0.025 0.01', rgba='1 0.8 0.1 1',
        )
