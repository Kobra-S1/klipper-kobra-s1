# This file may be distributed under the terms of the GNU GPLv3 license.

# [load_cell_probe] reports a tap whose ascent fit fails as a rejected
# sample (probe.SampleRejected), so samples_tolerance_mode: cluster can drop
# it and tap again instead of aborting the mesh.
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import load_cell_probe, probe
import gcode

class FakeMcu:
    def is_fileoutput(self):
        return False

class FakePrinter:
    command_error = gcode.CommandError

class FakeProbingMove:
    _mcu = FakeMcu()

class FakeSensor:
    def get_samples_per_second(self):
        return 1280.

class FakeTimeParam:
    def __init__(self, seconds):
        self.seconds = seconds
    def get(self, gcmd=None):
        return self.seconds

def make_config_helper(min_free_air_time, max_unload_distance=0.):
    helper = load_cell_probe.LoadCellProbeConfigHelper.__new__(
        load_cell_probe.LoadCellProbeConfigHelper)
    helper._sensor = FakeSensor()
    helper._min_free_air_time_param = FakeTimeParam(min_free_air_time)
    helper._max_unload_distance_param = FakeTimeParam(max_unload_distance)
    return helper

def make_tap(min_free_air_time=0., max_unload_distance=0.):
    tap = load_cell_probe.TappingMove.__new__(load_cell_probe.TappingMove)
    tap._printer = FakePrinter()
    tap._load_cell_probing_move = FakeProbingMove()
    tap._config_helper = make_config_helper(min_free_air_time,
                                            max_unload_distance)
    tap._best_fit = load_cell_probe.LCBestFit(tap._printer)
    return tap

def ascent(forces, start=10., sps=1280.):
    """(time, grams) samples, one per sensor period, z = 1 um per sample"""
    return [(start + i / sps, f) for i, f in enumerate(forces)]

def analyze(samples, min_free_air_time=0., max_unload_distance=0.):
    # z follows time: the nozzle lifts 1 um per sample
    load_cell_probe._lookup_z_pos = lambda toolhead, t: (t - 10.) * 1.28
    try:
        return make_tap(min_free_air_time, max_unload_distance)._analyze_ascent(
            None, samples, 10., None, 0.)
    except Exception as e:
        return e

def test_a_clean_tap_fits_at_the_knee():
    # 100 samples unloading, then 100 in free air
    forces = [200. - 2. * i for i in range(100)] + [0.] * 100
    z = analyze(ascent(forces))
    assert abs(z - 0.099) < 0.002, z

def test_a_tap_still_unloading_at_the_window_end_is_rejected():
    # the force falls over the whole window: something still pulls
    forces = [300. - 0.7 * i for i in range(384)]
    e = analyze(ascent(forces))
    assert isinstance(e, probe.SampleRejected), e
    assert 'above' in str(e), e

def test_a_tap_with_too_little_free_air_is_rejected():
    # 60 free-air samples (47 ms) fit, but are short of 0.08 s
    forces = [200. - 2. * i for i in range(100)] + [0.] * 60
    assert not isinstance(analyze(ascent(forces)), Exception)
    e = analyze(ascent(forces), min_free_air_time=0.08)
    assert isinstance(e, probe.SampleRejected), e
    assert 'free air' in str(e), e

def test_a_tap_with_enough_free_air_passes_the_minimum():
    forces = [200. - 2. * i for i in range(100)] + [0.] * 120
    z = analyze(ascent(forces), min_free_air_time=0.08)
    assert abs(z - 0.099) < 0.002, z

def test_the_free_air_minimum_converts_seconds_to_samples():
    assert make_config_helper(0.08).get_min_free_air_samples() == 103
    # off (the default): upstream's minimum of 3 samples
    assert make_config_helper(0.).get_min_free_air_samples() == 3

def test_a_tap_unloading_over_a_long_lift_is_rejected():
    # 0.3 mm of lift before the force is gone: something soft was squashed
    forces = [300. - 1. * i for i in range(300)] + [0.] * 84
    assert not isinstance(analyze(ascent(forces)), Exception)
    e = analyze(ascent(forces), max_unload_distance=0.22)
    assert isinstance(e, probe.SampleRejected), e
    assert 'unload' in str(e), e

def test_a_normal_unload_passes_the_maximum():
    # 0.1 mm of unloading, the KS1's usual
    forces = [200. - 2. * i for i in range(100)] + [0.] * 100
    z = analyze(ascent(forces), max_unload_distance=0.22)
    assert abs(z - 0.099) < 0.002, z

def test_too_few_ascent_samples_is_rejected():
    e = analyze(ascent([10., 0.]))
    assert isinstance(e, probe.SampleRejected), e

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
