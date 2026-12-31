"""The body as 23 segments: which segment hangs on which, and the joint between them.

The segments are those of `human_msgs/Segment`. A joint has three rotations, one in each plane
of the body, in this order from the parent to the child: sagittal, frontal, transverse. Their names
are `<joint>_<plane>`, and their positive directions are the same on both sides:

    sagittal    flexion; at the ankle and the toes, toes up; for the trunk, bending forward
    frontal     abduction, away from the middle; for the trunk, bending to the right
    transverse  internal rotation; for the trunk, turning to the left

Every segment has the axes of the body when the person stands upright with the arms down: x to the
front, y to the left, z up. That pose is zero for every joint.
"""

PLANES = ('sagittal', 'frontal', 'transverse')

# segment: (the segment it hangs on, the joint between them, the kind of segment in the tables)
TRUNK = {
    'pelvis': (None, None, 'pelvis'),
    'l5': ('pelvis', 'l5_s1', 'l5'),
    'l3': ('l5', 'l4_l3', 'l3'),
    't12': ('l3', 'l1_t12', 't12'),
    't8': ('t12', 't9_t8', 't8'),
    'neck': ('t8', 't1_c7', 'neck'),
    'head': ('neck', 'c1_head', 'head'),
}
LIMB = {  # of one side: the names get the side in front
    'shoulder': ('t8', 'clavicle', 'shoulder'),
    'upper_arm': ('shoulder', 'shoulder', 'upper_arm'),
    'forearm': ('upper_arm', 'elbow', 'forearm'),
    'hand': ('forearm', 'wrist', 'hand'),
    'upper_leg': ('pelvis', 'hip', 'upper_leg'),
    'lower_leg': ('upper_leg', 'knee', 'lower_leg'),
    'foot': ('lower_leg', 'ankle', 'foot'),
    'toe': ('foot', 'toe', 'toe'),
}
SIDES = ('right', 'left')


def parts():
    """Give the names of the joints, without a side and a plane."""
    return [joint for _, joint, _ in (*TRUNK.values(), *LIMB.values()) if joint is not None]


def segments():
    """Give every segment as {name: (parent, joint, kind, side)}, a parent before its children."""
    table = {name: (*entry, None) for name, entry in TRUNK.items()}
    for side in SIDES:
        for name, (parent, joint, kind) in LIMB.items():
            parent = parent if parent in TRUNK else f'{side}_{parent}'
            table[f'{side}_{name}'] = (parent, f'{side}_{joint}', kind, side)
    return table


# Every joint of the body, each plane of it: right_knee_sagittal and so on.
JOINTS = [
    f'{joint}_{plane}'
    for _, joint, _, _ in segments().values()
    if joint is not None
    for plane in PLANES
]


def axis(joint, plane):
    """Give the axis about which a positive angle of a joint turns its child, in the body axes.

    `joint` is the name without the plane, such as `right_knee` or `l5_s1`.
    """
    side = joint.split('_')[0] if joint.split('_')[0] in SIDES else None
    part = joint[len(side) + 1 :] if side else joint
    if plane == 'sagittal':
        # Forward is a turn about the axis to the right for a limb that hangs down, and about
        # the axis to the left for the trunk, which stands up. A knee flexes backward.
        return (0.0, 1.0, 0.0) if side is None or part == 'knee' else (0.0, -1.0, 0.0)
    if plane == 'frontal':
        return (-1.0, 0.0, 0.0) if side == 'right' else (1.0, 0.0, 0.0)
    if plane == 'transverse':
        return (0.0, 0.0, -1.0) if side == 'left' else (0.0, 0.0, 1.0)
    raise ValueError(f"'{plane}' is not a plane: {PLANES}")
