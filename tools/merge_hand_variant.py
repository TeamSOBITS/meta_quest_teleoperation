#!/usr/bin/env python3
"""Add a second end-effector variant to a robot model URDF (one model holds both hands; the app shows the one on /tf).

    python3 tools/merge_hand_variant.py BASE.urdf VARIANT.urdf NAME OUT.urdf
    e.g. VARIANT = xacro sobit_home_robot.urdf.xacro hand_left_type:=yubi hand_right_type:=yubi, NAME = yubi

Links only in VARIANT (and their joints) are copied as they are, so their names match the robot's /tf. Links in both
whose joint differs (parent or origin, e.g. hand_*_end_effector_link) get a copy "<link>__NAME" attached as in VARIANT;
RobotModel pins the shared link to that copy while the variant is active. Materials missing in BASE are copied.
Prints the variant's subtree roots (links only in VARIANT whose parent is in BASE): RobotProfile.handVariants.roots.
"""
import os
import copy
import sys
import xml.etree.ElementTree as ET


REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def joint_key(j):
    o = j.find('origin')
    return (j.find('parent').get('link'), j.get('type'),
            (o.get('xyz'), o.get('rpy')) if o is not None else None)


def main(base_path, variant_path, name, out_path):
    base_tree = ET.parse(base_path)
    base, var = base_tree.getroot(), ET.parse(variant_path).getroot()
    blinks = {l.get('name'): l for l in base.findall('link')}
    vlinks = {l.get('name'): l for l in var.findall('link')}
    bjoints = {j.find('child').get('link'): j for j in base.findall('joint')}
    vjoints = {j.find('child').get('link'): j for j in var.findall('joint')}

    only = [n for n in vlinks if n not in blinks]
    # Shared links re-attached under the variant's links (directly or through another such link); other
    # differences (BASE older than VARIANT elsewhere in the robot) are left as in BASE.
    shared, grew = [], True
    while grew:
        grew = False
        for n in vlinks:
            if n in blinks and n in vjoints and n in bjoints and n not in shared \
                    and joint_key(vjoints[n]) != joint_key(bjoints[n]) \
                    and vjoints[n].find('parent').get('link') in set(only) | set(shared):
                shared.append(n)
                grew = True
    dup = {n: f'{n}__{name}' for n in shared}

    bmats = {m.get('name') for m in base.findall('material')}
    for m in var.findall('material'):
        if m.get('name') not in bmats:
            base.append(copy.deepcopy(m))
    for n in only:
        base.append(copy.deepcopy(vlinks[n]))
        if n in vjoints:
            base.append(copy.deepcopy(vjoints[n]))
    for n in shared:
        link = copy.deepcopy(vlinks[n])
        link.set('name', dup[n])
        base.append(link)
        j = copy.deepcopy(vjoints[n])
        j.set('name', f"{j.get('name')}__{name}")
        j.find('child').set('link', dup[n])
        parent = j.find('parent').get('link')
        j.find('parent').set('link', dup.get(parent, parent))
        base.append(j)

    src = os.path.relpath(os.path.abspath(variant_path), REPO)  # repo-relative: no home paths in committed URDFs
    base.insert(0, ET.Comment(f' variant "{name}" merged from {src} by tools/merge_hand_variant.py '))
    base_tree.write(out_path, xml_declaration=True, encoding='utf-8')
    roots = [n for n in only if n in vjoints and vjoints[n].find('parent').get('link') in blinks]
    print(f'{len(only)} variant links, {len(shared)} shared links copied as __{name}: {shared}')
    print('roots:', roots)


if __name__ == '__main__':
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    main(*sys.argv[1:])
