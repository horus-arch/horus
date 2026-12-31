#!/usr/bin/env python3
"""A study as a program: the same walk at two speeds, with a mark before each.

ros2 launch horus_bringup setup.launch.py setup:=demo web:=false
ros2 run horus_commander two_speeds.py
"""

from horus_commander import Horus

with Horus() as horus:
    horus.ready()
    horus.select('S01', create=True)
    with horus.program('exo', name='two_speeds') as exo:
        exo.run('home')
        for speed in (0.5, 1.0):
            horus.mark(f'walks at {speed} of its speed')
            exo.run('walk', duration=6.0, speed=speed)
        exo.run('home')
    print(horus.trial)
