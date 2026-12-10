"""Generate an absolute-mesh-path URDF for this computer; standard library only."""
from pathlib import Path
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parent
tree = ET.parse(root / 'robot.urdf')
for mesh in tree.findall('.//mesh'):
    path = (root / mesh.get('filename')).resolve()
    if not path.is_file():
        raise FileNotFoundError(path)
    mesh.set('filename', path.as_posix())
ET.indent(tree, space='  ')
out = root / 'robot_absolute.urdf'
tree.write(out, encoding='utf-8', xml_declaration=True)
print(out)
