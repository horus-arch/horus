"""The console tool `horus`: what an operator does, one command each.

    horus status
    horus subject S01 --create
    horus run Walk
    horus stop

Every command is a few calls of the class Horus, so a script can do the same.
"""

import argparse
import contextlib
import math
import os
import re
import select
import sys
import threading
import time

from horus_commander.horus import Horus, HorusError
from horus_commander.recording import Recording


def number(text):
    """Read `name=value`."""
    name, _, value = text.partition('=')
    try:
        return name, float(value)
    except ValueError:
        raise argparse.ArgumentTypeError(f"'{text}' is not <name>=<number>") from None


def status(horus, given):
    """Print the mode, and what is wrong."""
    while True:
        state = horus.state
        lines = [f'{horus.mode}: {state.reason}']
        if state.tree:
            who = f', started by {state.requester}' if state.requester else ''
            moves = ', '.join(state.may_move) or 'nothing'
            lines.append(f'  runs       {state.tree} (moves {moves}{who})')
        try:
            lines.append(f'  subject    {horus.subject or "none"}')
        except HorusError:
            lines.append('  subject    not known: no session runs')
        for word, texts in (
            ('fault', state.faults),
            ('waits for', state.waiting),
            ('warning', state.warnings),
            ('off', state.switched_off),
            ('actuators off', state.actuators_off),
        ):
            lines += [f'  {word:<10} {text}' for text in texts]
        if not given.watch:
            print('\n'.join(lines))
            return
        print('\033[2J\033[H' + '\n'.join(lines), flush=True)
        time.sleep(0.5)


def said(mark):
    """Say a mark in words."""
    return f'mark {mark.number} at {mark.seconds:.2f} s' + (mark.text and f': {mark.text}')


def mark(horus, given):
    """Mark this moment of the trial, or write the text of a mark."""
    print(said(horus.mark(given.text, given.number)))


def mark_lines(horus, lines):
    """Mark the moment at which each line comes, with the line as its text."""
    for line in lines:
        try:
            print(said(horus.mark(line)), flush=True)
        except HorusError as error:  # the trial has ended, or the session does not run
            print(f'no mark: {error}', flush=True)


def in_front():
    """Whether what is typed is for this program. In the background (`&`) it is for the shell.

    A program that reads the terminal from the background is halted, and its heartbeat with it.
    """
    try:
        return os.tcgetpgrp(sys.stdin.fileno()) == os.getpgrp()
    except OSError:  # a terminal that no shell shares with it, as one that a program opened
        return True


def typed():
    """Give the lines that somebody types, without holding the terminal between them."""
    while True:
        if not in_front():
            time.sleep(0.5)
        elif select.select([sys.stdin], [], [], 0.5)[0] and in_front():
            line = sys.stdin.readline()
            if not line:
                return  # Ctrl-D
            yield line


def runs(horus, what):
    """Say that something runs, and let the person at a terminal mark moments of it."""
    print(f'{what} runs. Ctrl-C stops it.', flush=True)
    if sys.stdin.isatty():
        print('Enter marks a moment of the trial, with what you typed before it.', flush=True)
        threading.Thread(target=mark_lines, args=(horus, typed()), daemon=True).start()


def recorded(outcome):
    """Say where the recording of something that ended is, and what it lacks."""
    if outcome.folder:
        print(outcome.folder)
    if outcome.problem:
        print(f'THE RECORDING: {outcome.problem}')


def run(horus, given):
    """Run a protocol to its end. Ctrl-C stops it."""
    horus.start(given.protocol)
    runs(horus, given.protocol)
    try:
        outcome = horus.wait()
    except KeyboardInterrupt:
        print()
        with contextlib.suppress(HorusError):  # it ended by itself just now
            horus.stop()
        recorded(horus.wait(horus.timeout))  # an error when it goes on: this operator leaves then
        sys.exit(130)
    recorded(outcome)
    if not outcome.succeeded:
        raise HorusError(outcome.reason)
    print(outcome.reason)


def move(horus, given):
    """Run one behavior of a device, as a program."""
    name = f'console_{given.behavior}'
    with horus.program(given.device, name=name) as device:
        runs(horus, f'{given.device} {given.behavior}')
        device.run(given.behavior, given.duration, given.speed, dict(given.input))


def attend(horus, _):
    """Be the operator until Ctrl-C, for whoever uses the topics and services directly."""
    horus.attend()
    print(f"You are the operator '{horus.name}'. Ctrl-C ends it.", flush=True)
    while True:
        time.sleep(1.0)


def subject(horus, given):
    """Say which subject is selected, or select one."""
    if given.name is not None:
        horus.select('' if given.name == 'none' else given.name, given.create)
        if given.measure:
            horus.measure(**dict(given.measure))
        for joint, least, most in given.limit:
            horus.limit(joint, least, most)
    if given.limits:
        for joint, one in horus.limits.items():
            print(f'{joint:<28}{side(one.min, one.min_given)}{side(one.max, one.max_given)}')
        return
    for one in horus.subjects():
        print(('* ' if one == horus.subject else '  ') + one)


def side(limit, own):
    """Give one side of a joint limit for people, in degrees, and whose it is."""
    if math.isnan(limit):
        return f'{"none":>10}         '
    return f'{math.degrees(limit):10.1f} {"subject" if own else "normal":<8}'


def calibrate(horus, given):
    """List the calibrations, run one, or list and load the saved results of one unit."""
    if given.node is None:
        for node, units in horus.calibrations().items():
            print(node)
            for one in units:
                done = one.file or 'not saved' if one.calibrated else 'not calibrated'
                print(f'  {one.calibration:<18}{one.unit:<26}{done}')
        return
    if given.calibration is None:
        raise HorusError(f'which calibration of {given.node}? See: horus calibrate')
    if given.saved or given.load is not None:
        return saved(horus, given)
    collects = any(
        one.until_done and one.calibration == given.calibration
        for one in horus.calibrations().get(given.node, [])
    )
    goal = horus.calibrate(
        given.node, given.calibration, given.unit, given.values, given.duration, wait=False
    )
    if collects:
        print('It collects. Press Enter when it is done, or Ctrl-C to keep nothing.', flush=True)
        try:
            pressed = False
            while goal.running and not pressed:  # somebody else can end it too, such as the page
                pressed = bool(select.select([sys.stdin], [], [], 0.2)[0])
            if pressed and not sys.stdin.readline():
                raise EOFError  # Ctrl-D, or nobody can press Enter
        except (EOFError, KeyboardInterrupt) as error:
            goal.cancel()
            raise HorusError('cancelled: nothing is saved') from error
        if pressed:
            goal.finish()
    print(goal.wait().summary.replace('; ', '\n'))  # one line for each unit


def saved(horus, given):
    """List the saved results of one unit, or use one of them again."""
    what = (given.node, given.calibration, given.unit)
    if not given.unit:
        raise HorusError('of which --unit? See: horus calibrate')
    found = horus.saved_calibrations(*what)
    if given.load is not None:
        if not 1 <= given.load <= len(found):
            raise HorusError(f'there is no saved result {given.load}: there are {len(found)}')
        horus.load_calibration(*what, found[given.load - 1].file)
        found = horus.saved_calibrations(*what)
    for place, one in enumerate(found, 1):
        # four digits are enough for a person, and the file has all of them
        result = re.sub(r'-?\d+\.\d+(e[-+]?\d+)?', lambda n: f'{float(n[0]):.4g}', one.result)
        print(f'{"*" if one.used else " "} {place:<4}{one.time[:19]:<21}{result.strip("{}")}')
    if not found:
        print('nothing is saved')


def sensor(horus, given):
    """List the sensors with their buttons, or press one."""
    if given.name is None:
        found = horus.sensors()
        names = [button.name for one in found.values() for button in one.buttons]
        width = max(map(len, names), default=0) + 2
        for node, one in found.items():
            print(node + ('' if one.lifecycle else '  (HORUS only starts it)'))
            for button in one.buttons:
                print(f'  {button.name:<{width}}{button.hint}'.rstrip())
        return
    if given.button is None:
        raise HorusError(f'which button of {given.name}? See: horus sensor')
    node = given.name if given.name.startswith('/') else f'/sensors/{given.name}'
    one = horus.sensors().get(node)
    for button in one.buttons if one else ():
        if button.name == given.button:
            if button.hint:
                print(button.hint, flush=True)
            if button.confirm and not (given.yes or sure(f'{button.name} of {node}')):
                raise HorusError('not done')
    print(horus.press(node, given.button))


def sure(what):
    """Ask the person at the terminal. Without one nobody can say yes."""
    if not sys.stdin.isatty():
        raise HorusError(f'{what} asks first: add --yes')
    return input(f'{what}: are you sure? [y/N] ').strip().lower() in ('y', 'yes')


def device(horus, given):
    """Say how a device is, or switch its hardware."""
    one = horus.device(given.name)
    if given.switch:
        one.on() if given.switch == 'on' else one.off()
        return
    print(f'{given.name}: {one.state}')
    for joint, position in sorted(one.positions.items()):
        print(f'  {joint:<26}{position:8.3f} rad')


def actuators(horus, given):
    """Switch the actuators of a device. The link stays: the device still measures."""
    one = horus.device(given.name)
    one.actuators_on() if given.switch == 'on' else one.actuators_off()


def finish(horus, given):
    """Ask what moves to end in its own way: of one device, or of all."""
    (horus.device(given.name) if given.name else horus).finish()


def setup(horus, given):
    """List the setups, start one, or stop the one that runs."""
    if given.name == 'stop':
        horus.stop_setup()
    elif given.name:
        who = {'none': ''}.get(given.subject, given.subject)
        horus.start_setup(given.name, who, given.create)
        print(f'{given.name} runs')
    else:
        for name, text in horus.setups().items():
            print(('* ' if name == horus.setup else '  ') + f'{name:<16}{text}')


def node(horus, given):
    """List the nodes of the setup, or start or stop one."""
    if given.name is None:
        nodes = horus.nodes()
        if not nodes:
            raise HorusError('no node is heard: no setup runs, or it is still starting')
        for name, state in nodes.items():
            print(f'  {name:<36}{state}')
    elif given.switch is None:
        raise HorusError('start or stop?')
    else:
        (horus.start_node if given.switch == 'start' else horus.stop_node)(given.name)


def new(given):
    """Make the package of a new device. HORUS does not run for it."""
    from horus_setup_assistant.questions import new as make  # only here: nothing else needs it

    try:
        make(given.source, given.into, given.yes, given.overwrite, dict(given.arg))
    except ValueError as error:
        raise HorusError(error) from error


def limit(text):
    """Read `joint=min:max` in degrees, where a side may be empty. Give them in radians."""
    joint, _, sides = text.partition('=')
    least, colon, most = sides.partition(':')
    try:
        if not (joint and colon):
            raise ValueError
        return joint, *(math.radians(float(one)) if one else None for one in (least, most))
    except ValueError:
        raise argparse.ArgumentTypeError(f"'{text}' is not <joint>=<min>:<max>") from None


def argument(text):
    """Read `name=value`, where the value is a text."""
    name, equals, value = text.partition('=')
    if not (name and equals):
        raise argparse.ArgumentTypeError(f"'{text}' is not <name>=<value>")
    return name, value


def parser():
    """Describe the commands."""
    root = argparse.ArgumentParser(prog='horus', description='HORUS from the console.')
    commands = root.add_subparsers(dest='command', required=True, metavar='command')

    def add(name, action, text):
        one = commands.add_parser(name, help=text, description=text)
        one.set_defaults(action=action)
        return one

    one = add('status', status, 'the mode, and what is wrong')
    one.add_argument('--watch', action='store_true', help='again and again')
    add('protocols', lambda h, _: print('\n'.join(h.protocols)), 'what can be started')
    one = add('run', run, 'run a protocol to its end; Ctrl-C stops it')
    one.add_argument('protocol')
    one = add('move', move, 'run one behavior of a device; Ctrl-C stops it')
    one.add_argument('device')
    one.add_argument('behavior')
    one.add_argument('--duration', type=float, help='end it after this time [s]')
    one.add_argument('--speed', type=float, default=0.0, help='a share of its own: 0.5 is half')
    one.add_argument('--input', type=number, action='append', default=[], metavar='NAME=VALUE')
    one = add('finish', finish, 'let the walk that runs end its step; the protocol goes on')
    one.add_argument('name', nargs='?', help='of this device only')
    add('stop', lambda h, _: h.stop(), 'stop what runs, whoever started it')
    add('estop', lambda h, _: h.emergency_stop(), 'EMERGENCY STOP of every device')
    add('reset', lambda h, _: h.reset(), 'release the emergency stop')
    add('attend', attend, 'be the operator, for the topics and services of ROS')
    one = add('subject', subject, 'list the subjects, or select one')
    one.add_argument('name', nargs='?', help='"none" selects no subject')
    one.add_argument('--create', action='store_true', help='make it when it does not exist')
    one.add_argument('--measure', type=number, action='append', default=[], metavar='NAME=VALUE')
    one.add_argument(
        '--limit',
        type=limit,
        action='append',
        default=[],
        metavar='JOINT=MIN:MAX',
        help='how far a joint of the subject goes [degrees]; an empty side: the normal one',
    )
    one.add_argument('--limits', action='store_true', help='list how far its joints go [degrees]')
    one = add('mark', mark, 'mark this moment of the trial, or write the text of a mark')
    one.add_argument('text', nargs='?', default='')
    one.add_argument('--number', type=int, default=0, help='the mark that gets the text')
    one = add('calibrate', calibrate, 'list the calibrations, run one, or load an older result')
    one.add_argument('node', nargs='?', help='e.g. /human/emg')
    one.add_argument('calibration', nargs='?', help='e.g. mvc')
    one.add_argument('--unit', default='', help='one muscle, segment or joint; all without it')
    one.add_argument('--values', type=float, nargs='+', default=[], help='for one that is typed')
    one.add_argument('--duration', type=float, default=0.0, help='how long it collects [s]')
    one.add_argument('--saved', action='store_true', help='list the saved results of the --unit')
    one.add_argument('--load', type=int, metavar='NUMBER', help='use this one of that list again')
    one = add('sensor', sensor, 'list the sensors with their buttons, or press one')
    one.add_argument('name', nargs='?', help='its name in the setup, e.g. imus')
    one.add_argument('button', nargs='?', help='e.g. Calibrate')
    one.add_argument('--yes', action='store_true', help='do not ask first')
    one = add('device', device, 'how a device is, or switch its hardware')
    one.add_argument('name')
    one.add_argument('switch', nargs='?', choices=('on', 'off'))
    one = add('actuators', actuators, 'switch the actuators of a device on or off')
    one.add_argument('name')
    one.add_argument('switch', choices=('on', 'off'))
    one = add('setup', setup, 'list the setups, start one, or stop it')
    one.add_argument('name', nargs='?', help='a setup, or "stop"')
    one.add_argument('--subject', help='for whom; without it the last one, "none" is nobody')
    one.add_argument('--create', action='store_true', help='make the subject')
    one = add('node', node, 'list the nodes of the setup, or start or stop one')
    one.add_argument('name', nargs='?', help='e.g. /sensors/emg')
    one.add_argument('switch', nargs='?', choices=('start', 'stop'))
    one = add('export', None, 'write what a trial recorded as CSV files, one for each topic')
    one.add_argument('trial', help='its folder, e.g. ~/horus_data/subjects/S01/trials/<trial>')
    one.add_argument('--into', help='the folder that gets them; without it `export` in the trial')
    one.add_argument('--topics', default='', help='only these, as a regular expression')
    one = add('new', None, 'make the package of a new device from its URDF, or change it')
    one.add_argument('source', help='a URDF or xacro file, the package, or a file with answers')
    one.add_argument('--into', default='.', help='the folder that gets the package')
    one.add_argument('--yes', action='store_true', help='ask nothing: take the usual answers')
    one.add_argument('--overwrite', action='store_true', help='also files changed by hand')
    one.add_argument('--arg', type=argument, action='append', default=[], metavar='NAME=VALUE')
    return root


def main():
    """Run one command. It ends with 1 and the reason when HORUS refuses."""
    given = parser().parse_args()
    try:
        if given.command == 'new':
            new(given)
            return 0
        if given.command == 'export':
            print(Recording(given.trial).write(given.into, given.topics, print))
            return 0
        with Horus() as horus:
            given.action(horus, given)
    except HorusError as error:
        print(f'horus: {error}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print()
        return 130
    return 0
