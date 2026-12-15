"""Command parsing and the queue behind "deliver all" (pure Python, no ROS).

The delivery node keeps one object's delivery in DeliverBehaviour. This file
adds the step above it: a list of objects to deliver one after another, so the
next search starts by itself when an object is finished.
"""

DEFAULT_SEQUENCE = ('large_sphere', 'cylinder', 'small_sphere')


def parse_command(text, known, default_sequence=DEFAULT_SEQUENCE):
    """Turn a command string into ('stop', []) or ('deliver', [names]).

    Accepted forms: "stop", "deliver <name>", "deliver <name> <name> ..."
    (spaces or commas between names) and "deliver all", which uses
    default_sequence. Return None for anything else, including an unknown
    or repeated object name.
    """
    words = text.replace(',', ' ').split()
    if words == ['stop']:
        return ('stop', [])
    if len(words) < 2 or words[0] != 'deliver':
        return None
    names = list(default_sequence) if words[1:] == ['all'] else words[1:]
    if len(set(names)) != len(names) or any(n not in known for n in names):
        return None
    return ('deliver', names)


class DeliverQueue:
    """Objects still to deliver, and how the finished ones went."""

    def __init__(self):
        self.waiting = []
        self.results = []

    def start(self, names):
        """Begin a new list; forget the results of the last one."""
        self.waiting = list(names)
        self.results = []

    def clear(self):
        """Drop the objects that have not been started yet."""
        self.waiting = []

    def next_name(self):
        """Return the next object to deliver, or None when the list is empty."""
        return self.waiting.pop(0) if self.waiting else None

    def record(self, name, state, reason):
        """Remember how one object's delivery ended."""
        self.results.append((name, state, reason))

    def delivered(self):
        """Return the names of the objects that finished with DONE."""
        return [n for (n, s, _r) in self.results if s == 'DONE']

    def hold_allowed(self, specs):
        """Return False when a ball is already in the bay from this list.

        Holding a ball against the back wall means driving into the bay. With
        another ball already there that can squeeze it out, so later balls are
        only left where they stopped. specs maps a name to its facts ('rolls').
        """
        return not any(specs[n]['rolls'] for n in self.delivered())

    def summary(self):
        """Return one line per finished object, for the log."""
        return '; '.join('%s %s%s' % (n, s, ' (%s)' % r if r else '')
                         for (n, s, r) in self.results)
