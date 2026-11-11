#!/usr/bin/env python3
"""Export expanded URDF for the portable gravity runtime; no ROS/motion side effects."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from gravity_model import GravityModel, finite

EFFORT_NAMES = ['openarm_%s_joint%d' % (side, number)
                for side in ('left', 'right') for number in range(1, 8)]


def export_model(xml, effort_names=None):
    """Return validated schema 1. The hash binds the exact expanded URDF bytes."""
    encoded = xml if isinstance(xml, bytes) else xml.encode('utf-8')
    model = GravityModel(xml)
    if model.root != 'world':
        raise ValueError('Gravity runtime requires world as the physical-up root')
    names = list(model.independent_joints)
    selected = list(EFFORT_NAMES if effort_names is None else effort_names)
    if not selected or len(selected) != len(set(selected)) or any(n not in names for n in selected):
        raise ValueError('Missing/duplicate independent effort joint')
    # Missing inertia is only intentional for the world and tool coordinate frames.
    unexpected = [n for n in model.missing_inertial_links
                  if n != 'world' and not n.endswith('_tcp')]
    if unexpected:
        raise ValueError('Unaccounted inertial links: '+', '.join(unexpected))
    indices = {name: i for i, name in enumerate(names)}
    link_indices = {model.root: 0}
    mass, com = model.links[model.root]
    bodies = [dict(parent=-1, coordinate=-1, kind=0, multiplier=1., offset=0.,
                   origin=[0., 0., 0.], rotation=[0., 0., 0., 1.], axis=[1., 0., 0.],
                   mass=mass, com=com)]
    for joint in model.order:
        coordinate, multiplier, offset = -1, 1., 0.
        if joint['kind'] != 'fixed':
            source, multiplier, offset = model.dependencies[joint['name']]
            coordinate = indices[source]
        mass, com = model.links[joint['child']]
        bodies.append(dict(parent=link_indices[joint['parent']], coordinate=coordinate,
            kind={'fixed': 0, 'revolute': 1, 'continuous': 1, 'prismatic': 2}[joint['kind']],
            multiplier=multiplier, offset=offset, origin=joint['origin'][0],
            rotation=joint['origin'][1], axis=joint['axis'], mass=mass, com=com))
        link_indices[joint['child']] = len(bodies)-1
    limits = {}
    robot = ET.fromstring(xml)
    for joint in robot.findall('joint'):
        name, kind = joint.get('name'), joint.get('type')
        limit = joint.find('limit')
        if limit is None:
            continue
        values = {key: finite(value) for key, value in limit.attrib.items()
                  if key in ('lower', 'upper', 'velocity', 'effort')}
        if ('lower' in values and 'upper' in values and values['lower'] > values['upper'] or
                any(values[key] < 0 for key in ('velocity', 'effort') if key in values)):
            raise ValueError('Invalid joint limits: '+name)
        if name in indices:
            limits[name] = values
    result = dict(schema=1, urdf_sha256=hashlib.sha256(encoded).hexdigest(),
                  position_names=names, effort_names=selected,
                  effort_indices=[indices[n] for n in selected], bodies=bodies,
                  position_limits=limits, missing_inertial_links=model.missing_inertial_links,
                  zero_mass_links=model.zero_mass_links,
                  body_names=[model.root]+[j['child'] for j in model.order])
    # Reject overflow in any derived/exported value as well as parsed source values.
    json.dumps(result, allow_nan=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', help='expanded URDF file')
    parser.add_argument('output', help='model JSON file')
    args = parser.parse_args()
    model = export_model(Path(args.urdf).read_bytes())
    Path(args.output).write_text(json.dumps(model, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print('Exported %d bodies, %d positions, %d efforts; URDF SHA256 %s' % (
        len(model['bodies']), len(model['position_names']), len(model['effort_names']), model['urdf_sha256']))


if __name__ == '__main__':
    main()
