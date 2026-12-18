"""Download and prepare the SDF assets named by the reference floor."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from io import BytesIO
import json
from pathlib import Path
from subprocess import run
from urllib.error import URLError
from urllib.parse import quote
from urllib.request import urlopen
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from PIL import Image
import yaml


def download_model(name, model_dir, pin):
    owner, model = name.split('/', 1)
    encoded = quote(model, safe='')
    url = (
        f'https://fuel.gazebosim.org/1.0/{quote(owner, safe="")}/models/'
        f'{encoded}/{pin["version"]}/{encoded}.zip'
    )
    for attempt in range(3):
        try:
            with urlopen(url, timeout=30) as response:
                archive = response.read()
            break
        except (OSError, URLError):
            if attempt == 2:
                raise
    if hashlib.sha256(archive).hexdigest() != pin['sha256']:
        raise ValueError(f'Gazebo Fuel archive checksum mismatch: {name}')
    with ZipFile(BytesIO(archive)) as zip_file:
        zip_file.extractall(model_dir, [
            member for member in zip_file.namelist()
            if not member.startswith('thumbnails/')
        ])


def prepare_formats(model_file):
    tree = ET.parse(model_file)
    model_dir = model_file.parent
    converted = set()
    for uri in tree.findall('.//mesh/uri'):
        if not uri.text.lower().endswith('.dae'):
            continue
        relative_path = uri.text
        if relative_path.startswith('model://'):
            _, _, relative_path = relative_path.removeprefix(
                'model://').partition('/')
        source = model_dir / relative_path
        target = source.with_suffix('.mujoco.obj')
        if target not in converted:
            run(
                ['assimp', 'export', source.name,
                    target.name, '-fobj', '-tri', '-ptv'],
                cwd=source.parent, check=True, capture_output=True, text=True,
            )
            converted.add(target)
        uri.text = uri.text[:-4] + '.mujoco.obj'
    if converted:
        tree.write(model_file, encoding='utf-8', xml_declaration=True)

    textures = {}
    for file in model_dir.rglob('*'):
        if file.suffix.lower() in {'.jpg', '.jpeg'}:
            target = file.with_suffix('.png')
            with Image.open(file) as image:
                image.convert('RGB').save(target)
            textures[file.name] = target.name
    if textures:
        for path in [model_file, *model_dir.rglob('*.mtl')]:
            text = path.read_text(encoding='utf-8')
            updated = text
            for old, new in textures.items():
                updated = updated.replace(old, new)
            if updated != text:
                path.write_text(updated, encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('building_map', type=Path)
    parser.add_argument('assets', type=Path)
    args = parser.parse_args()
    version_file = Path(__file__).with_name('fuel_versions.json')
    pins = json.loads(version_file.read_text())
    building = yaml.safe_load(args.building_map.read_text())
    levels = building['levels']
    reference = building.get('reference_level_name') or next(iter(levels))
    models = levels[reference].get('models') or []
    names = sorted({model['model_name'] for model in models})

    def prepare(name):
        model_dir = args.assets / name
        model_file = model_dir / 'model.sdf'
        if name in pins:
            download_model(name, model_dir, pins[name])
        if not model_file.is_file():
            raise FileNotFoundError(f'No SDF for {name} at {model_file}')
        prepare_formats(model_file)
        print(f'Prepared {name}', flush=True)

    with ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(prepare, names))
    print(f'Prepared {len(names)} model types for {len(models)} instances '
          f'on {reference}')


if __name__ == '__main__':
    main()
