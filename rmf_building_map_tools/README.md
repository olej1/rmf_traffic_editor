# building\_map\_tools package

This package provides tools for manipulating and format-converting building maps.

## MuJoCo world generation

```sh
ros2 run rmf_building_map_tools building_map_generator mujoco \
  input.building.yaml output/scene.xml output/models
```

The generator exports the reference floor of a `reference_image` map with
distance measurements. It uses metres and reuses the Traffic Editor map
coordinate transform. The MJCF floor follows the map's floor polygons and
preserves cutouts. The scene also includes box walls, open doorways and
static markers for robot spawn poses.

To add furniture, supply a local directory containing the SDF descriptions
and their referenced mesh/texture files. The path under this directory must
match the map's `model_name`. For example, `OpenRobotics/OfficeChairBlack`
uses `OpenRobotics/OfficeChairBlack/model.sdf`.

```sh
ros2 run rmf_building_map_tools building_map_generator mujoco \
  input.building.yaml output/scene.xml output/models --asset-dir source-models
```

The exporter uses the model's visual and collision geometries separately.
It supports meshes, boxes and cylinders and copies referenced meshes and
diffuse textures to the output models directory. Supply meshes and textures
in MuJoCo-compatible formats. Clinic models with Collada meshes or JPEG
textures can be prepared as OBJ meshes and PNG textures before export.
Keep this directory with the scene, preserving the relative paths in MJCF.
SDF plugins and joint dynamics are outside this export. Without
`--asset-dir`, the scene contains just the floor, walls and robot spawn markers.

## Quality Declaration

This package claims to be in the **Quality Level 4** category. See the [Quality Declaration](QUALITY_DECLARATION.md) for more details.
