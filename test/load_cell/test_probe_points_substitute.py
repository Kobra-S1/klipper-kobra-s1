# This file may be distributed under the terms of the GNU GPLv3 license.

# ProbePointsHelper (bed_mesh and the other multi-point probes) with
# failed_point_substitute_distance set: a point whose taps never agree (a
# residue blob on the bed under it) is probed again beside it, towards the
# middle of the probed area, instead of aborting the whole run.
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import probe, manual_probe
import gcode

class FakeToolhead:
    def __init__(self):
        self.moves = []
    def manual_move(self, coord, speed):
        self.moves.append(list(coord))
    def get_last_move_time(self):
        return 0.

class FakeGcode:
    def __init__(self):
        self.messages = []
    def respond_info(self, msg):
        self.messages.append(msg)

class FakeSession:
    """Fails the first `failures[xy]` attempts at a point, else z=0.1."""
    def __init__(self, toolhead, failures, error=None):
        self.toolhead = toolhead
        self.failures = dict(failures)
        self.error = error
        self.results = []
    def _xy(self):
        xy = [m for m in self.toolhead.moves if m[0] is not None][-1]
        return (xy[0], xy[1])
    def run_probe(self, gcmd):
        xy = self._xy()
        if self.failures.get(xy, 0) > 0:
            self.failures[xy] -= 1
            raise self.error or probe.SamplesDisagree(
                "Probe samples exceed samples_tolerance")
        self.results.append(manual_probe.ProbeResult(
            xy[0], xy[1], 0.1, xy[0], xy[1], 0.1))
    def pull_probed_results(self):
        res, self.results = self.results, []
        return res
    def end_probe_session(self):
        pass

class FakeProbe:
    def __init__(self, session):
        self.session = session
    def get_probe_params(self, gcmd):
        return {'lift_speed': 5.}
    def get_offsets(self, gcmd):
        return (0., 0., 0.)
    def start_probe_session(self, gcmd):
        return self.session

class FakePrinter:
    command_error = gcode.CommandError
    def __init__(self, session_failures, error=None):
        self.toolhead = FakeToolhead()
        self.gcode = FakeGcode()
        self.session = FakeSession(self.toolhead, session_failures, error)
        self.objects = {'toolhead': self.toolhead, 'gcode': self.gcode,
                        'probe': FakeProbe(self.session)}
    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

class FakeConfig:
    def __init__(self, printer, options):
        self.printer = printer
        self.options = options
    def get_printer(self):
        return self.printer
    def get_name(self):
        return 'bed_mesh'
    def get(self, option, default=None):
        return self.options.get(option, default)
    def getfloat(self, option, default, **kw):
        return self.options.get(option, default)
    def getint(self, option, default, **kw):
        return self.options.get(option, default)

class FakeGcmd:
    def get(self, name, default=None):
        return default
    def get_float(self, name, default, **kw):
        return default

POINTS = [(5., 5.), (45., 5.), (5., 45.), (45., 45.)]

def run(failures, distance=3., max_substitutes=3, error=None,
        points=POINTS):
    printer = FakePrinter(failures, error)
    results = []
    def finalize(positions):
        results.extend(positions)
    options = {'failed_point_substitute_distance': distance,
               'failed_point_max_substitutes': max_substitutes}
    helper = probe.ProbePointsHelper(FakeConfig(printer, options),
                                     finalize, points)
    probe.manual_probe.verify_no_manual_probe = lambda printer: None
    try:
        helper.start_probe(FakeGcmd())
    except gcode.CommandError as e:
        return e, printer
    return results, printer

def xy(results):
    return [(r.bed_x, r.bed_y) for r in results]

def test_without_failures_every_point_is_probed_where_generated():
    results, printer = run({})
    assert xy(results) == POINTS, xy(results)

def test_a_failed_point_is_probed_again_beside_it_towards_the_middle():
    results, printer = run({(5., 5.): 1})
    assert xy(results) == [(8., 5.)] + POINTS[1:], xy(results)
    assert any('substitut' in m and '8.0' in m
               for m in printer.gcode.messages), printer.gcode.messages

def test_the_next_spot_is_tried_when_the_first_substitute_fails_too():
    results, printer = run({(45., 45.): 1, (42., 45.): 1})
    assert xy(results)[3] == (45., 42.), xy(results)

def test_a_point_failing_on_every_spot_aborts():
    e, printer = run({(5., 5.): 1, (8., 5.): 1, (5., 8.): 1, (8., 8.): 1})
    assert isinstance(e, probe.SamplesDisagree), e

def test_more_failed_points_than_allowed_abort():
    e, printer = run({(5., 5.): 1, (45., 5.): 1}, max_substitutes=1)
    assert isinstance(e, gcode.CommandError), e
    assert 'failed_point_max_substitutes' in str(e), e

def test_other_probe_errors_are_not_substituted():
    e, printer = run({(5., 5.): 1},
                     error=gcode.CommandError("No trigger on probe"))
    assert 'No trigger' in str(e), e

def xy_moves(printer):
    return [(m[0], m[1]) for m in printer.toolhead.moves if m[0] is not None]

def inside(spot, points):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return (min(xs) <= spot[0] <= max(xs)) and (min(ys) <= spot[1] <= max(ys))

def test_a_single_column_substitutes_along_the_column():
    column = [(5., 5.), (5., 45.)]
    results, printer = run({(5., 5.): 1}, points=column)
    assert xy(results) == [(5., 8.), (5., 45.)], xy(results)
    assert all(inside(m, column) for m in xy_moves(printer)), \
        xy_moves(printer)

def test_an_area_narrower_than_the_distance_is_never_left():
    # 1 mm wide: a 3 mm step in X would leave it, a 1 mm one is too short
    narrow = [(5., 5.), (6., 5.), (5., 45.), (6., 45.)]
    results, printer = run({(5., 5.): 1}, points=narrow)
    assert xy(results)[0] == (5., 8.), xy(results)
    assert all(inside(m, narrow) for m in xy_moves(printer)), \
        xy_moves(printer)

def test_off_by_default_a_failed_point_aborts():
    e, printer = run({(5., 5.): 1}, distance=0.)
    assert isinstance(e, probe.SamplesDisagree), e

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
