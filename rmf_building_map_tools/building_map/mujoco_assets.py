"""Import the visual and collision geometry of local SDF furniture."""

from math import cos, degrees, sin
from os.path import relpath
from pathlib import Path
from shutil import copyfile
from xml.etree import ElementTree as ET


def pose_attributes(element):
    pose = element.find('pose')
    if pose is None:
        return {}
    if pose.attrib:
        raise ValueError('only default SDF pose frames are supported')
    x, y, z, roll, pitch, yaw = map(float, pose.text.split())
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    return {
        'pos': f'{x} {y} {z}',
        'quat': (
            f'{cr * cp * cy + sr * sp * sy} {sr * cp * cy - cr * sp * sy} '
            f'{cr * sp * cy + sr * cp * sy} {cr * cp * sy - sr * sp * cy}'
        ),
    }


def diffuse_rgba(element):
    components = element.findtext('material/diffuse', '0.7 0.7 0.7 1').split()
    if len(components) == 3:
        components.append('1')
    return ' '.join(components)


class FurnitureAssets:
    def __init__(self, assets, source, destination, scene_dir):
        self.assets = assets
        self.source = source.resolve(strict=True)
        self.destination = destination
        self.scene_dir = scene_dir
        self.models = {}
        self.meshes = {}

    def add_models(self, world, level):
        # The same asset definition serves every placement on the map.
        for number, instance in enumerate(level.models):
            name = instance.model_name
            if name not in self.models:
                self.models[name] = self.load_model(name)
            x, y = level.transform.transform_point((instance.x, instance.y))
            yaw = degrees(instance.yaw + level.transform.rotation)
            placement = ET.SubElement(
                world, 'body', name=f'furniture_{number}_{instance.name}',
                pos=f'{x:.6f} {y:.6f} {instance.z:.6f}',
                euler=f'0 0 {yaw:.6f}',
            )
            placement.append(self.models[name])

    def load_model(self, name):
        root = (self.source / name).resolve()
        if not root.is_relative_to(self.source):
            raise ValueError(f'invalid model path: {name}')
        model = ET.parse(root / 'model.sdf').getroot().find('model')
        if model is None or not model.findall('link'):
            raise ValueError(f'expected linked SDF geometry for {name}')
        body = ET.Element('body', pose_attributes(model))
        for link in model.findall('link'):
            link_body = ET.SubElement(body, 'body', pose_attributes(link))
            for visual in link.findall('visual'):
                attrs = self.geometry(root, visual, with_material=True)
                ET.SubElement(
                    link_body, 'geom', attrs, contype='0', conaffinity='0',
                )
            for collision in link.findall('collision'):
                attrs = self.geometry(root, collision, with_material=False)
                ET.SubElement(link_body, 'geom', attrs, rgba='0 0 0 0')
        return body

    def geometry(self, root, element, with_material):
        shape, = element.find('geometry')
        attrs = pose_attributes(element)
        attrs['type'] = shape.tag
        if shape.tag == 'mesh':
            uri = shape.findtext('uri')
            if uri.startswith('model://'):
                model_name, _, uri = uri[len('model://'):].partition('/')
                if model_name.casefold() != root.name.casefold():
                    raise ValueError(f'expected a local mesh for {root.name}')
            path = (root / uri).resolve()
            scale = shape.findtext('scale', '1 1 1')
            key = (path, scale)
            if key not in self.meshes:
                mesh = f'furniture_mesh_{len(self.meshes)}'
                self.meshes[key] = mesh
                ET.SubElement(self.assets, 'mesh', name=mesh,
                              file=self.copy_asset(path, root), scale=scale)
            attrs['mesh'] = self.meshes[key]
            if with_material:
                attrs.update(self.material(root, path, element))
        elif shape.tag == 'box':
            attrs['size'] = ' '.join(
                str(float(value) / 2)
                for value in shape.findtext('size').split()
            )
            if with_material:
                attrs['rgba'] = diffuse_rgba(element)
        elif shape.tag == 'cylinder':
            radius = float(shape.findtext('radius'))
            half_length = float(shape.findtext('length')) / 2
            attrs['size'] = f'{radius} {half_length}'
            if with_material:
                attrs['rgba'] = diffuse_rgba(element)
        else:
            raise ValueError(
                f'unsupported furniture geometry {shape.tag!r} in {root.name}')
        return attrs

    def copy_asset(self, path, root):
        if not path.is_relative_to(root):
            raise ValueError(f'asset is outside model directory: {path}')
        output = self.destination / path.relative_to(self.source)
        output.parent.mkdir(parents=True, exist_ok=True)
        if path != output.resolve():
            copyfile(path, output)
        return Path(relpath(output, self.scene_dir)).as_posix()

    def material(self, root, mesh, element):
        texture = element.findtext('material/pbr/metal/albedo_map')
        if not texture:
            # Office OBJ assets use one diffuse image per visual mesh.
            mtl = mesh.with_suffix('.mtl')
            if mtl.is_file():
                for line in mtl.read_text(encoding='utf-8').splitlines():
                    key, _, value = line.strip().partition(' ')
                    if key == 'map_Kd':
                        texture = value.strip()
                        break
        if not texture:
            return {'rgba': diffuse_rgba(element)}
        texture = texture.removeprefix(f'model://{root.name}/')
        path = (mesh.parent / texture).resolve()
        if not path.is_file():
            path = (root / texture).resolve()
        name = f'furniture_material_{len(self.assets)}'
        ET.SubElement(self.assets, 'texture', name=name, type='2d',
                      file=self.copy_asset(path, root))
        ET.SubElement(self.assets, 'material', name=name, texture=name)
        return {'material': name}
