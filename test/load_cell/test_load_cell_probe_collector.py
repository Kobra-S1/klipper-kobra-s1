# This file may be distributed under the terms of the GNU GPLv3 license.

# [load_cell_probe] stops its sample collector when a probe or tap fails. A
# collector left running keeps every sensor sample for the rest of the
# session; full garbage collections then grow until the reactor stalls and
# the mainboard shuts down with "Timer too close" (upstream PR #7401).
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import load_cell_probe, probe

class CommandError(Exception):
    pass

class FakeCollector:
    def __init__(self):
        self.stopped = 0
    def stop_collecting(self):
        self.stopped += 1
        return [], 0

class FakeHoming:
    def __init__(self, error=None, trigger_z=0.2):
        self.error = error
        self.trigger_z = trigger_z
    def probing_move(self, endstop, pos, speed, check_movement=True):
        if self.error:
            raise self.error
        return [0., 0., self.trigger_z]
    def check_probe_first_home(self, gcmd):
        return False

class FakeToolhead:
    def __init__(self, error=None):
        self.error = error
        self.moves = []
    def get_position(self):
        return [0., 0., 1.5, 0.]
    def get_last_move_time(self):
        return 10.
    def manual_move(self, pos, speed):
        self.moves.append(list(pos))
        if self.error:
            raise self.error

class FakePrinter:
    command_error = CommandError
    def __init__(self, homing, toolhead):
        self.objects = {'homing': homing, 'toolhead': toolhead}
    def lookup_object(self, name):
        return self.objects[name]
    def get_start_args(self):
        return {}

class FakeLoadCell:
    def is_calibrated(self):
        return True

class FakeParamHelper:
    def get_probe_params(self, gcmd):
        return {'probe_speed': 3., 'lift_speed': 5.,
                'load_cell_retract_dist': 2.}

def make_probing_move(printer, collector):
    move = load_cell_probe.LoadCellProbingMove.__new__(
        load_cell_probe.LoadCellProbingMove)
    move._printer = printer
    move._load_cell = FakeLoadCell()
    move._param_helper = FakeParamHelper()
    move._probe_endstop = object()
    move._z_min_position = -5.
    move._pause_and_tare = lambda gcmd: None
    move._start_collector = lambda: collector
    return move

def make_tapping_move(printer, collector):
    tap = load_cell_probe.TappingMove.__new__(load_cell_probe.TappingMove)
    tap._printer = printer
    tap._load_cell_probing_move = make_probing_move(printer, collector)
    return tap

def raises(fn, error):
    try:
        fn()
    except type(error) as e:
        return e is error
    return False

def test_a_successful_probing_move_hands_the_running_collector_back():
    collector = FakeCollector()
    printer = FakePrinter(FakeHoming(), FakeToolhead())
    epos, returned = make_probing_move(printer, collector).probing_move(None)
    assert returned is collector
    assert collector.stopped == 0, collector.stopped

def test_a_failed_probing_move_stops_the_collector_and_reraises():
    collector = FakeCollector()
    error = CommandError("Communication timeout during homing")
    printer = FakePrinter(FakeHoming(error), FakeToolhead())
    move = make_probing_move(printer, collector)
    assert raises(lambda: move.probing_move(None), error)
    assert collector.stopped == 1, collector.stopped

def test_a_tap_triggered_before_the_descent_is_rejected_after_a_lift():
    # force already over the trigger at the start (a bead or string still
    # pressing): lift clear and let the sample loop tap again
    collector = FakeCollector()
    printer = FakePrinter(FakeHoming(trigger_z=1.5), FakeToolhead())
    move = make_probing_move(printer, collector)
    try:
        move.probing_move(None)
    except probe.SampleRejected as e:
        assert 'prior to movement' in str(e), e
    else:
        assert False, "accepted a tap that never moved"
    assert collector.stopped == 1, collector.stopped
    assert printer.objects['toolhead'].moves == [[0., 0., 3.5, 0.]], \
        printer.objects['toolhead'].moves

def test_a_tap_that_moved_is_not_lifted_by_the_probing_move():
    collector = FakeCollector()
    printer = FakePrinter(FakeHoming(), FakeToolhead())
    make_probing_move(printer, collector).probing_move(None)
    assert printer.objects['toolhead'].moves == [], \
        printer.objects['toolhead'].moves

def test_a_failed_tap_lift_stops_the_collector_and_reraises():
    collector = FakeCollector()
    error = CommandError("Move out of range")
    printer = FakePrinter(FakeHoming(), FakeToolhead(error))
    tap = make_tapping_move(printer, collector)
    assert raises(lambda: tap.run_tap(None), error)
    assert collector.stopped == 1, collector.stopped

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
