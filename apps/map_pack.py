"""Export a portable SDF scene. The native driver reads the source map separately."""
from pathlib import Path
import argparse
import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED
import os
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("map", help="identifier in maps/")
parser.add_argument("output", type=Path)
args = parser.parse_args()
if not args.map.replace('-', '').replace('_', '').isalnum():
    parser.error('Expected a map identifier')
folder = Path('build')/(args.map+'-pack')
env = os.environ.copy()
env.pop('VD_SPECTATOR', None)
subprocess.run(['./sim','export',args.map,str(folder)],check=True,env=env)
sdf = (folder/'cedar.sdf').read_text().replace(folder.resolve().as_uri()+'/', '')
root = ET.fromstring(sdf)
for uri in root.findall('.//uri'):
    if not uri.text.startswith('meshes/') or not (folder/uri.text).is_file():
        raise ValueError('Unresolved geometry '+uri.text)
world = json.loads((folder/'active-world.json').read_text())
prefix = args.map+'/'
readme = f"""# {world['name']}

This is the generated standalone Gazebo Fortress scene. In a shell with
Gazebo Fortress installed, unpack the full directory and run

    cd {args.map}
    IGN_GAZEBO_RESOURCE_PATH="$PWD" ign gazebo ./cedar.sdf

The file contains the physical landscape, road markings, control housings,
vehicle, cameras and actor slots. To run traffic, traffic lights, estimation
and route following, use the Vautonomous Driving source project with

    ./sim start --map {args.map}

The source maps here use metric coordinates. Edit them in the project's
maps/ directory to keep physics, navigation and visualization synchronized.
"""
with ZipFile(args.output,'w',ZIP_DEFLATED,compresslevel=6) as archive:
    archive.writestr(prefix+'cedar.sdf',sdf)
    archive.writestr(prefix+'README.md',readme)
    for path in sorted(folder.rglob('*')):
        if path.is_file() and path.name!='cedar.sdf':
            archive.write(path,prefix+str(path.relative_to(folder)))
    for path in sorted(Path('maps').glob('*')):
        if path.is_file():
            archive.write(path,prefix+str(path))
print('Wrote',args.output)
