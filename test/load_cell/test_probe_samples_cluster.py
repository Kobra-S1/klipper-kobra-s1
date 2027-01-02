# This file may be distributed under the terms of the GNU GPLv3 license.

# [probe] samples_tolerance_mode: "cluster" keeps tapping one point until
# `samples` taps agree within samples_tolerance and drops the rest (load cell
# taps through an ooze drop read high); "restart", upstream's behaviour and
# the default, discards every tap at the point on a spread violation.
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import probe, manual_probe
import gcode

CommandError = gcode.CommandError

class FakeGcmd:
    def __init__(self):
        self.messages = []
    def get_command(self):
        return "PROBE"
    def respond_info(self, msg):
        self.messages.append(msg)
    def error(self, msg):
        return CommandError(msg)

class FakeToolhead:
    def __init__(self):
        self.lifts = 0
    def get_status(self, eventtime):
        return {'homed_axes': 'xyz'}
    def get_position(self):
        return [45., 81.663, 0., 0.]
    def manual_move(self, pos, speed):
        self.lifts += 1

class FakeReactor:
    def monotonic(self):
        return 0.

class FakeGcode:
    def respond_info(self, msg):
        pass

class FakePrinter:
    command_error = CommandError
    def __init__(self):
        self.toolhead = FakeToolhead()
    def lookup_object(self, name):
        return {'toolhead': self.toolhead, 'gcode': FakeGcode()}[name]
    def get_reactor(self):
        return FakeReactor()
    def register_event_handler(self, event, cb):
        pass
    def send_event(self, event, *args):
        pass

class FakeConfig:
    def __init__(self, printer):
        self.printer = printer
    def get_printer(self):
        return self.printer

class FakeHwSession:
    """Answers each tap with the next height from a fixed list."""
    def __init__(self, heights):
        self.heights = list(heights)
        self.taps = 0
    def run_probe(self, gcmd):
        z = self.heights[self.taps]
        self.taps += 1
        if z is None:
            # a tap the probe ran but could not trust (a failed load cell fit)
            raise probe.SampleRejected("Insufficient ascent samples")
        self.result = manual_probe.ProbeResult(45., 81.663, z, 45., 81.663, z)
    def pull_probed_results(self):
        return [self.result]

class FakeParamHelper:
    def __init__(self, mode, retries=3):
        self.params = {'probe_speed': 3., 'lift_speed': 5., 'samples': 3,
                       'sample_retract_dist': 2., 'samples_tolerance': 0.03,
                       'samples_tolerance_retries': retries,
                       'samples_result': 'median',
                       'samples_tolerance_mode': mode}
    def get_probe_params(self, gcmd=None):
        return self.params

def run(heights, mode, retries=3, samples=3):
    printer = FakePrinter()
    hw = FakeHwSession(heights)
    param_helper = FakeParamHelper(mode, retries)
    param_helper.params['samples'] = samples
    helper = probe.SampleAveragingHelper(
        FakeConfig(printer), param_helper, lambda g: hw)
    helper.start_probe_session(None)
    gcmd = FakeGcmd()
    try:
        helper.run_probe(gcmd)
        z = helper.pull_probed_results()[0].bed_z
    except CommandError as e:
        z = e
    return z, hw.taps, gcmd.messages

def test_three_agreeing_taps_give_their_median_after_three_taps():
    z, taps, messages = run([0.021, 0.020, 0.023], 'cluster')
    assert z == 0.021, z
    assert taps == 3, taps
    assert not any('discarded' in m for m in messages), messages

def test_an_ooze_outlier_costs_one_extra_tap_and_is_dropped():
    # 45,81.663 from a KS1 mesh: an ooze tap, then three clean ones
    z, taps, messages = run([0.587, 0.0213, 0.0206, 0.0226], 'cluster')
    assert z == 0.0213, z
    assert taps == 4, taps
    assert any('discarded' in m and '0.587' in m for m in messages), messages

def test_an_outlier_between_agreeing_taps_is_dropped():
    z, taps, messages = run([0.020, 0.45, 0.021, 0.022], 'cluster')
    assert z == 0.021, z
    assert taps == 4, taps

def test_no_agreement_within_samples_plus_retries_taps_is_an_error():
    z, taps, messages = run([0.30, 0.10, 0.50, 0.20, 0.0, 0.4], 'cluster')
    assert isinstance(z, CommandError), z
    assert 'samples_tolerance' in str(z), z
    assert taps == 6, taps

def test_a_rejected_tap_is_dropped_like_an_outlier():
    z, taps, messages = run([None, 0.020, 0.021, 0.022], 'cluster')
    assert z == 0.021, z
    assert taps == 4, taps
    assert any('rejected' in m and 'Insufficient' in m
               for m in messages), messages

def test_rejected_taps_count_towards_the_tap_limit():
    z, taps, messages = run([None, 0.02, None, 0.021, None, None], 'cluster')
    assert isinstance(z, CommandError), z
    assert taps == 6, taps

def test_a_single_sample_probe_taps_again_after_a_rejected_tap():
    # G28 Z homes with SAMPLES=1: a rejected homing tap is repeated
    z, taps, messages = run([None, 0.020], 'cluster', samples=1)
    assert z == 0.020, z
    assert taps == 2, taps

def test_restart_mode_stops_on_a_rejected_tap():
    z, taps, messages = run([None, 0.020, 0.021, 0.022], 'restart')
    assert isinstance(z, CommandError), z
    assert 'Insufficient' in str(z), z
    assert taps == 1, taps

def test_restart_mode_still_discards_every_tap_on_a_violation():
    # upstream: the outlier and the clean tap after it are both thrown away
    z, taps, messages = run([0.587, 0.0213, 0.0206, 0.0226, 0.0210],
                            'restart')
    assert z == 0.0210, z
    assert taps == 5, taps
    assert any('Retrying' in m for m in messages), messages

class FakeParamConfig:
    """A [probe] section with only samples_tolerance_mode set."""
    def __init__(self, options):
        self.options = options
    def get_printer(self):
        return self
    def lookup_object(self, name):
        return self
    def create_gcode_command(self, *args):
        return FakeParamGcmd({})
    def getfloat(self, option, default, **kw):
        return default
    def getint(self, option, default, **kw):
        return default
    def getchoice(self, option, choices, default):
        value = self.options.get(option, default)
        assert value in choices, value
        return value

class FakeParamGcmd:
    def __init__(self, params):
        self.params = params
    def get_float(self, name, default, **kw):
        return default
    def get_int(self, name, default, **kw):
        return default
    def get(self, name, default):
        return self.params.get(name, default)
    def error(self, msg):
        return CommandError(msg)

def test_the_mode_is_read_from_the_config_and_overridden_per_command():
    helper = probe.ProbeParameterHelper(
        FakeParamConfig({'samples_tolerance_mode': 'cluster'}))
    assert helper.get_probe_params()['samples_tolerance_mode'] == 'cluster'
    gcmd = FakeParamGcmd({'SAMPLES_TOLERANCE_MODE': 'restart'})
    assert helper.get_probe_params(gcmd)['samples_tolerance_mode'] \
        == 'restart'

def test_an_unknown_mode_on_the_command_is_an_error():
    helper = probe.ProbeParameterHelper(FakeParamConfig({}))
    assert helper.get_probe_params()['samples_tolerance_mode'] == 'restart'
    gcmd = FakeParamGcmd({'SAMPLES_TOLERANCE_MODE': 'median'})
    try:
        helper.get_probe_params(gcmd)
    except CommandError as e:
        assert 'median' in str(e), e
    else:
        assert False, "accepted SAMPLES_TOLERANCE_MODE=median"

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
