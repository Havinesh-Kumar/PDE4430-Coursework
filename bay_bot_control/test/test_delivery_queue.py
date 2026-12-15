"""Tests for the command parser and the delivery queue (no ROS needed)."""
from bay_bot_control.delivery_queue import DEFAULT_SEQUENCE, DeliverQueue, parse_command

KNOWN = ('large_sphere', 'small_sphere', 'cylinder')


def test_single_object_and_stop():
    assert parse_command('deliver cylinder', KNOWN) == ('deliver', ['cylinder'])
    assert parse_command('stop', KNOWN) == ('stop', [])


def test_several_objects_with_spaces_or_commas():
    expected = ('deliver', ['small_sphere', 'cylinder'])
    assert parse_command('deliver small_sphere cylinder', KNOWN) == expected
    assert parse_command('deliver small_sphere,cylinder', KNOWN) == expected


def test_all_uses_the_default_sequence():
    assert parse_command('deliver all', KNOWN) == ('deliver', list(DEFAULT_SEQUENCE))
    assert parse_command('deliver all', KNOWN, ('cylinder',)) == ('deliver', ['cylinder'])


def test_bad_commands_are_refused():
    for text in ('', 'deliver', 'deliver ball', 'deliver cylinder cylinder', 'go cylinder',
                 'stop now', 'deliver all cylinder'):
        assert parse_command(text, KNOWN) is None, text


def test_queue_hands_out_objects_in_order_and_summarises():
    q = DeliverQueue()
    q.start(['large_sphere', 'cylinder'])
    assert q.next_name() == 'large_sphere'
    q.record('large_sphere', 'DONE', 'in the bay')
    assert q.next_name() == 'cylinder'
    q.record('cylinder', 'FAILED', '')
    assert q.next_name() is None
    assert q.summary() == 'large_sphere DONE (in the bay); cylinder FAILED'


def test_clear_drops_the_rest_and_start_forgets_old_results():
    q = DeliverQueue()
    q.start(['large_sphere', 'cylinder'])
    q.next_name()
    q.record('large_sphere', 'DONE', '')
    q.clear()
    assert q.next_name() is None and len(q.results) == 1
    q.start(['small_sphere'])
    assert q.results == [] and q.next_name() == 'small_sphere'


def test_a_ball_is_held_only_while_no_other_ball_is_in_the_bay():
    specs = {'large_sphere': {'rolls': True}, 'small_sphere': {'rolls': True},
             'cylinder': {'rolls': False}}
    q = DeliverQueue()
    q.start(['cylinder', 'large_sphere', 'small_sphere'])
    assert q.hold_allowed(specs)
    q.record('cylinder', 'DONE', '')
    assert q.hold_allowed(specs)                 # a cylinder does not get in the way
    q.record('large_sphere', 'FAILED', '')
    assert q.hold_allowed(specs)                 # a failed delivery is not in the bay
    q.record('large_sphere', 'DONE', '')
    assert not q.hold_allowed(specs)
    assert q.delivered() == ['cylinder', 'large_sphere']
