"""Download the Gazebo Fuel models used by the generator into models/fuel/: python3 fetch_fuel_models.py.

Each model is downloaded at the version pinned in furniture_catalogue.py and stored as
models/fuel/<owner>/<name>/, without its preview thumbnails. Its model.sdf is changed to point to its own files
by relative paths instead of model:// links, so Gazebo finds them without any search path being set, and textures
larger than MAX_TEXTURE pixels are shrunk to it, as the full-size ones made Gazebo very slow to load a world.
Shrinking needs Pillow (sudo apt install python3-pil).
generate_world.py uses these copies when they exist, and downloads from Fuel otherwise.
Run it again after adding or changing a Fuel model in the catalogue; models already at the right version are skipped.
"""
import io
from pathlib import Path
import re
import shutil
import urllib.parse
import urllib.request
import zipfile

from furniture_catalogue import CATALOGUE


ROOT = Path(__file__).resolve().parent
FUEL_FOLDER = ROOT / 'models' / 'fuel'
VERSION_FILE = 'FUEL_VERSION'
MAX_TEXTURE = 1024  # pixels along the longer side; the drone camera is only 320 x 240
TEXTURE_TYPES = ('.png', '.jpg', '.jpeg')


def local_folder(model):
    """Where a Fuel model is stored. Spaces become underscores, so the path can go in a world file as it is."""
    return FUEL_FOLDER / model.owner / model.name.replace(' ', '_')


def fuel_models():
    models = {m for items in CATALOGUE.values() for item in items for m in (item.model,) + item.alternatives}
    return sorted((m for m in models if m.owner), key=lambda m: (m.owner, m.name))


def texture_path(mtl, name):
    if (mtl.parent / name).exists():
        return name
    for found in mtl.parent.parent.rglob(Path(name).name):
        return Path('..', found.relative_to(mtl.parent.parent)).as_posix()
    return name


def shrink_textures(folder):
    """Shrink every texture in folder larger than MAX_TEXTURE, keeping its file name and format. Returns the count."""
    from PIL import Image  # imported here so the rest of the script works without Pillow
    shrunk = 0
    for path in folder.rglob('*'):
        if path.suffix.lower() not in TEXTURE_TYPES:
            continue
        with Image.open(path) as image:
            if max(image.size) <= MAX_TEXTURE:
                continue
            scale = MAX_TEXTURE / max(image.size)
            small = image.resize((round(image.width * scale), round(image.height * scale)), Image.LANCZOS)
            if path.suffix.lower() == '.png':
                small.save(path, optimize=True)
            else:
                small.convert('RGB').save(path, quality=92)
        shrunk += 1
    return shrunk


def fetch(model):
    folder = local_folder(model)
    version_file = folder / VERSION_FILE
    if version_file.exists() and version_file.read_text().strip() == str(model.version):
        return False
    url = (f'https://fuel.gazebosim.org/1.0/{model.owner}/models/{urllib.parse.quote(model.name)}/{model.version}/'
           f'{urllib.parse.quote(model.name)}.zip')
    data = urllib.request.urlopen(url, timeout=120).read()
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        for entry in archive.infolist():
            path = Path(entry.filename)
            if entry.is_dir() or 'thumbnails' in path.parts or '..' in path.parts or path.is_absolute():
                continue
            target = folder / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(archive.read(entry))
    for sdf in folder.glob('*.sdf'):
        # model://<model folder>/meshes/x.dae -> meshes/x.dae, relative to the model.sdf
        sdf.write_text(re.sub(r'model://[^/<"\s]+/', '', sdf.read_text()))
    for mtl in folder.rglob('*.mtl'):
        # Some models keep textures in materials/textures/ but name them as if beside the mesh, which only works
        # through Gazebo's search paths. Point to where they really are.
        mtl.write_text(re.sub(r'^(\s*map_\w+\s+)(\S+)$', lambda m: m.group(1) + texture_path(mtl, m.group(2)),
                              mtl.read_text(errors='ignore'), flags=re.M))
    version_file.write_text(f'{model.version}\n')
    return True


def main():
    models = fuel_models()
    for model in models:
        fetched = fetch(model)
        shrunk = shrink_textures(local_folder(model))
        size = sum(f.stat().st_size for f in local_folder(model).rglob('*') if f.is_file())
        state = 'downloaded' if fetched else 'already up to date'
        note = f', {shrunk} texture{"s" if shrunk > 1 else ""} shrunk to {MAX_TEXTURE} px' if shrunk else ''
        print(f'{model.owner}/{model.name} v{model.version}: {state}{note} ({size / 1e6:.1f} MB)', flush=True)
    total = sum(f.stat().st_size for f in FUEL_FOLDER.rglob('*') if f.is_file())
    print(f'{len(models)} models in {FUEL_FOLDER.relative_to(ROOT)}, {total / 1e6:.0f} MB in total.')


if __name__ == '__main__':
    main()
