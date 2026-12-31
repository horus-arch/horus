"""Print the robot description of a body, from a few measurements or from the file of a subject.

ros2 run horus_human_description body --height 1.80 --mass 80
"""

import argparse
import importlib
import sys

from horus_human_description import body_model, subject_file
from horus_human_description.body_look import Look
from horus_human_description.scaling import Scaling

METHOD = 'horus_human_description.scaling:Proportional'


def method(path=METHOD):
    """Load a scaling method by the module and the class that name it, as `module:Class`."""
    module, _, name = path.partition(':')
    try:
        found = getattr(importlib.import_module(module), name)
    except (ImportError, AttributeError, ValueError) as problem:
        raise ValueError(f"there is no scaling method '{path}': {problem}") from problem
    if not (isinstance(found, type) and issubclass(found, Scaling)):
        raise ValueError(f"'{path}' is not a scaling method")
    return found()


def build(folder=None, proportions='male', scaling=METHOD, **measurements):
    """Give the body of a subject from its folder, or from measurements when there is no folder."""
    if folder is not None:
        proportions, measurements = subject_file.read(folder, proportions)
    return method(scaling).scale(measurements, subject_file.table(proportions))


def main():
    """Read the arguments and print the description."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--subject', help='folder of a subject, with its subject.yaml')
    parser.add_argument('--height', type=float, default=0.0, help='[m], 0: as in the table')
    parser.add_argument('--mass', type=float, default=0.0, help='[kg], 0: as in the table')
    parser.add_argument('--proportions', default='male', help='table: male, female or a file')
    parser.add_argument('--prefix', default='human_', help='in front of the name of every link')
    parser.add_argument('--look', default='', help='file of a look: meshes instead of shapes')
    arguments, _ = parser.parse_known_args()  # ROS adds its own arguments
    try:
        body = build(
            arguments.subject, arguments.proportions, height=arguments.height, mass=arguments.mass
        )
        look = Look(arguments.look, method()) if arguments.look else None
    except ValueError as problem:
        sys.exit(str(problem))
    sys.stdout.write(body_model.urdf(body, arguments.prefix, look=look))
