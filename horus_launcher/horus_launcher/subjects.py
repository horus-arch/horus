"""For whom a setup is started: the drivers get what this subject uses.

A driver reads its settings when it starts, so the subject is chosen first. What is made for a
subject, such as the settings of a pair of insoles that fits, is in `uses` of the file of the
subject (see horus_human_description). Nothing here knows ROS nodes.
"""

from horus_human_description import subject_file as file
from horus_session.data_storage import NOBODY, DataStorage, valid


def known(setup):
    """Give the names of the subjects of a setup, and the one that was selected last."""
    _has_file(setup)
    store = DataStorage(setup.data_root)
    return store.names(), store.selected()


def choose(setup, given='', create=False):
    """Give the setup as it is for a subject, the name of the subject, and what else it uses.

    `given` is empty for the subject that was selected last, and `none` for nobody. What else it
    uses are the names of its `uses` that this setup does not have. Raise ValueError with the
    reason when there is no such subject, or when what it uses cannot be read.
    """
    _has_file(setup)
    store = DataStorage(setup.data_root)
    subject = store.selected() if given == '' else '' if given == NOBODY else given
    if not subject:
        return setup, '', []
    if not valid(subject):
        raise ValueError('a subject has letters, digits, "_" and "-" only')
    if create:
        store.create(subject)
    elif not store.has(subject):
        raise ValueError(f"there is no subject '{subject}' in {store.root}")
    used = file.uses(store.subjects / subject)
    return setup.for_subject(used), subject, [name for name in used if name not in setup.own]


def select(setup, subject):
    """Remember the subject: the session of the setup starts with it."""
    DataStorage(setup.data_root).select(subject)


def _has_file(setup):
    """Refuse a setup with a launch file of its own: nobody knows where its subjects are."""
    if setup.launch:
        raise ValueError('it has its own launch file: select the subject when it runs')
