from pathlib import Path
from subprocess import run
import sys
from xml.etree import ElementTree as ET

import pytest
from shapely.geometry import Polygon
from shapely.ops import unary_union


@pytest.mark.parametrize('with_assets', [False, True])
def test_mujoco_exports_scaled_geometry_and_spawn(tmp_path, with_assets):
    package_root = Path(__file__).resolve().parents[1]
    source = tmp_path / 'input map.building.yaml'
    source.write_text(
        """name: test_map
levels:
  Ground:
    vertices:
      - [0, 0, 0, ""]
      - [100, 0, 0, ""]
      - [100, 50, 0, "", {spawn_robot_name: [1, demo_robot],
                           spawn_robot_type: [1, TinyRobot]}]
      - [0, 50, 0, "", {spawn_robot_name: [1, unused]}]
    measurements:
      - [0, 1, {distance: [3, 4.0]}]
    walls:
      - [0, 1, {}]
    lanes:
      - [1, 2, {orientation: [1, backward]}]
    floors:
      - {vertices: [0, 1, 2]}
""",
        encoding='utf-8',
    )
    asset_args = []
    if with_assets:
        assets = tmp_path / 'source assets'
        chair = assets / 'Test' / 'Chair'
        chair.mkdir(parents=True)
        (chair / 'chair.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n'
            'f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n',
            encoding='utf-8',
        )
        (chair / 'model.sdf').write_text(
            '<sdf version="1.6"><model name="Chair"><link name="link">'
            '<visual name="chair"><geometry><mesh><uri>'
            'model://Chair/chair.obj</uri></mesh></geometry></visual>'
            '<visual name="leg"><geometry><cylinder><radius>0.1</radius>'
            '<length>0.4</length></cylinder></geometry>'
            '<material><diffuse>0.2 0.3 0.4</diffuse></material></visual>'
            '<collision name="chair"><geometry><box><size>1 2 3</size>'
            '</box></geometry></collision></link></model></sdf>',
            encoding='utf-8',
        )
        with source.open('a', encoding='utf-8') as map_file:
            map_file.write(
                '    models:\n'
                '      - {name: chair_one, model_name: Test/Chair, '
                'x: 50, y: 25, yaw: 0, z: 0}\n'
                '      - {name: chair_two, model_name: Test/Chair, '
                'x: 25, y: 30, yaw: 1.5, z: 0}\n'
            )
        asset_args = ['--asset-dir', str(assets)]
    output = tmp_path / 'output scene.xml'
    models = tmp_path / 'generated models'
    result = run(
        [sys.executable, '-m', 'building_map_generator.building_map_generator',
         'mujoco', str(source), str(output), str(models), *asset_args],
        cwd=package_root,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert models.is_dir()
    scene = ET.parse(output).getroot()
    assert scene.tag == 'mujoco'
    wall = scene.find('./worldbody/geom[@name="wall_00"]')
    assert tuple(map(float, wall.attrib['pos'].split())) == (2, 0, 1.25)
    assert tuple(map(float, wall.attrib['size'].split())) == (2, 0.075, 1.25)
    robot = scene.find('./worldbody/body[@name="demo_robot"]')
    assert tuple(map(float, robot.attrib['pos'].split())) == (4, -2, 0)
    assert tuple(map(float, robot.attrib['euler'].split())) == (0, 0, 90)
    assert scene.find('./worldbody/body[@name="unused"]') is None
    if with_assets:
        mesh, = scene.findall('./asset/mesh[@file]')
        assert (output.parent / mesh.attrib['file']).is_file()
        for name, expected_pos in (
            ('furniture_0_chair_one', (2, -1, 0)),
            ('furniture_1_chair_two', (1, -1.2, 0)),
        ):
            furniture = scene.find(f'./worldbody/body[@name="{name}"]')
            assert tuple(
                map(float, furniture.attrib['pos'].split())) == expected_pos
            assert furniture.find(
                './/geom[@type="mesh"]').attrib['contype'] == '0'
            leg = furniture.find('.//geom[@type="cylinder"]')
            assert leg.attrib['size'] == '0.1 0.2'
            assert leg.attrib['rgba'] == '0.2 0.3 0.4 1'
            collision = furniture.find('.//geom[@type="box"]')
            assert tuple(map(float, collision.attrib['size'].split())) == (
                0.5, 1, 1.5)
            assert collision.attrib.get('contype', '1') == '1'


def test_mujoco_floor_preserves_concave_contour_and_hole(tmp_path):
    source = tmp_path / 'map.building.yaml'
    source.write_text(
        """name: floor_test
levels:
  Ground:
    vertices:
      - [0, 0, 0, ""]
      - [6, 0, 0, ""]
      - [6, 2, 0, ""]
      - [3, 2, 0, ""]
      - [3, 5, 0, ""]
      - [0, 5, 0, ""]
      - [1, 1, 0, ""]
      - [2, 1, 0, ""]
      - [2, 3, 0, ""]
      - [1, 3, 0, ""]
    measurements:
      - [0, 1, {distance: [3, 6.0]}]
    floors:
      - {vertices: [0, 1, 2, 3, 4, 5]}
    holes:
      - {vertices: [6, 7, 8, 9]}
""",
        encoding='utf-8',
    )
    output = tmp_path / 'floor.xml'
    result = run(
        [sys.executable, '-m', 'building_map_generator.building_map_generator',
         'mujoco', str(source), str(output), str(tmp_path / 'models')],
        cwd=Path(__file__).resolve().parents[1],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    scene = ET.parse(output).getroot()
    geoms = scene.findall('./worldbody/body[@name="floor"]/geom')
    assert geoms
    triangles = []
    for geom in geoms:
        mesh_name = geom.attrib['mesh']
        mesh = scene.find(f'./asset/mesh[@name="{mesh_name}"]')
        coords = list(map(float, mesh.attrib['vertex'].split()))
        assert len(coords) == 18
        assert sorted(set(coords[2::3])) == [-0.1, 0]
        triangles.append(Polygon([
            (x, y) for x, y, z in zip(coords[::3], coords[1::3], coords[2::3])
            if z == 0
        ]))
    expected = Polygon(
        [(0, 0), (6, 0), (6, -2), (3, -2), (3, -5), (0, -5)],
        [[(1, -1), (2, -1), (2, -3), (1, -3)]],
    )
    assert unary_union(triangles).symmetric_difference(expected).area < 1e-9
