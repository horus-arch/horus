"""How a body is drawn with meshes instead of simple shapes: a look, read from a file.

```yaml
proportions: male          # table for what is not measured of the person of the meshes
anthropometrics:           # that person, measured like a subject (human_msgs/Anthropometrics)
  height: 1.713
  hip_height: 0.855
meshes:                    # by kind of segment; a segment of a kind that is not here is not drawn
  upper_leg: package://my_package/meshes/upper_leg.stl
  pelvis:
    mesh: package://my_package/meshes/upper_body.stl
    origin: [0.0, 0.0, -0.060]   # where the frame of the mesh is in the segment [m]
```

A mesh is in the axes of its segment, of the left side or of the middle: the right side is the left
one mirrored. The body of the person of the meshes is built like the body of a subject. A mesh, and
its origin, are then stretched along each axis as far as its segment is from that body to the body
that is drawn. Along an axis on which the segment hardly reaches, they are stretched as the height.
"""

from pathlib import Path
from xml.sax.saxutils import quoteattr

import yaml

from horus_human_description import skeleton, subject_file
from horus_human_description.body_model import numbers

REACH = 0.01  # a segment that reaches less far along an axis is stretched there as the height [m]


class Look:
    """The meshes of a look, and the body of the person that they were made for."""

    def __init__(self, path, scaling):
        """Read a look. A file that cannot be one raises ValueError, with the reason."""
        try:
            data = yaml.safe_load(Path(path).expanduser().read_text()) or {}
        except (OSError, yaml.YAMLError) as problem:
            raise ValueError(f'the look {path} cannot be read: {problem}') from problem
        if not isinstance(data, dict) or not isinstance(data.get('meshes'), dict):
            raise ValueError(f'the look {path} has no meshes')
        table = subject_file.table(data.get('proportions') or 'male')
        self.body = scaling.scale(data.get('anthropometrics') or {}, table)
        kinds = {entry[2] for entry in skeleton.segments().values()}
        self.meshes = {}  # by kind of segment: the file and the origin [m]
        for kind, entry in data['meshes'].items():
            if kind not in kinds:
                raise ValueError(f"the look {path} has a mesh for '{kind}', which is no segment")
            entry = {'mesh': entry} if isinstance(entry, str) else entry
            origin = entry.get('origin') or [0.0, 0.0, 0.0]
            if not entry.get('mesh') or len(origin) != 3:
                raise ValueError(f"the look {path}: '{kind}' needs a mesh, and an origin of 3")
            self.meshes[kind] = (str(entry['mesh']), tuple(float(value) for value in origin))

    def shape(self, body, segment):
        """Give the lines that draw a segment of a body: none when the look has no mesh for it."""
        _, _, kind, side = skeleton.segments()[segment.name]
        if kind not in self.meshes:
            return []
        mesh, origin = self.meshes[kind]
        theirs = self.body.segments[segment.name].end
        tall = body.height / self.body.height
        scale = [
            abs(mine / their) if abs(their) >= REACH else tall
            for mine, their in zip(segment.end, theirs, strict=True)
        ]
        if side == 'right':
            scale[1] = -scale[1]  # the mesh is of the left side
        place = [factor * value for factor, value in zip(scale, origin, strict=True)]
        return [
            f'      <origin xyz="{numbers(place)}"/>',
            f'      <geometry><mesh filename={quoteattr(mesh)} scale="{numbers(scale)}"/>'
            '</geometry>',
        ]
