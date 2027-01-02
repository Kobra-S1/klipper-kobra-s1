# This file may be distributed under the terms of the GNU GPLv3 license.

# [load_cell] reads the sensor only while a client needs it (upstream PR
# #7391). A sensor streaming from Klipper's start keeps streaming after the
# host goes away; behind the Kobra S1's UART bridge that flooded the nozzle
# MCU's line and the next connect timed out.
import collections, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import load_cell, load_cell_probe

class FakeSensor:
    def __init__(self):
        self.clients = []
    def add_client(self, cb):
        self.clients.append(cb)
    def deliver(self):
        """One bulk message to every subscribed client; drops those that
        return False, as bulk_sensor does."""
        msg = {'data': [(1., 100)], 'errors': 0, 'overflows': 0}
        self.clients = [cb for cb in self.clients if cb(msg)]

class FakePrinter:
    def __init__(self):
        self.events = []
    def send_event(self, event, *args):
        self.events.append(event)

def make_load_cell():
    cell = load_cell.LoadCell.__new__(load_cell.LoadCell)
    cell.printer = FakePrinter()
    cell.sensor = FakeSensor()
    cell._sensor_msgs = []
    cell._sensor_session = 0
    cell._force_buffer = collections.deque(maxlen=10)
    cell.counts_per_gram = None
    cell.tare_counts = None
    cell.reference_tare_counts = None
    return cell

def test_ready_does_not_start_the_sensor():
    cell = make_load_cell()
    cell._handle_do_ready(0.)
    assert cell.sensor.clients == [], cell.sensor.clients

def test_the_sensor_streams_between_start_and_finish_only():
    cell = make_load_cell()
    cell._start_sensor()
    cell.sensor.deliver()
    assert len(cell._sensor_msgs) == 1, cell._sensor_msgs
    cell._finish_sensor()
    cell.sensor.deliver()
    assert cell.sensor.clients == [], "still subscribed after finish"
    assert cell._sensor_msgs == [], cell._sensor_msgs

class FakeLoadCell:
    def __init__(self):
        self.clients = []
    def add_client(self, cb):
        self.clients.append(cb)
    def deliver(self):
        self.clients = [cb for cb in self.clients if cb({})]

def make_session(cell):
    session = load_cell_probe.TapSession.__new__(load_cell_probe.TapSession)
    session._load_cell = cell
    session._results = []
    session._in_session = False
    return session

def test_a_probe_session_holds_the_sensor_until_it_ends():
    cell = FakeLoadCell()
    session = make_session(cell)
    session.start_probe_session(None)
    session.start_probe_session(None)  # G28 then mesh: one client, not two
    cell.deliver()
    assert len(cell.clients) == 1, cell.clients
    session.end_probe_session()
    cell.deliver()
    assert cell.clients == [], "the session kept the sensor running"

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
