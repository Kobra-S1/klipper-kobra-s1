# This file may be distributed under the terms of the GNU GPLv3 license.

# [garbage_collection] during a homing or probing move: a full collection
# blocks the reactor long enough (145 ms measured on a BTT CB2 during a load
# cell probe) for the stepper queue of the move to run dry, and the MCU shuts
# down with "Timer too close". During such a move only the young generation
# is collected; outside it, collection is as upstream's.
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import garbage_collection

class FakeReactor:
    def set_idle_notifier(self, cb):
        self.idle = cb
    def set_latency_notifier(self, *args):
        pass
    def register_callback(self, cb):
        pass

class FakePrinter:
    def __init__(self):
        self.reactor = FakeReactor()
        self.handlers = {}
    def get_reactor(self):
        return self.reactor
    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)
    def send_event(self, event, *args):
        for cb in self.handlers.get(event, []):
            cb(*args)

class FakeConfig:
    def __init__(self, printer):
        self.printer = printer
    def get_printer(self):
        return self.printer

class FakeGc:
    """Counts as if every generation were due; records what was collected."""
    def __init__(self):
        self.collected = []
    def get_count(self):
        return (800, 20, 20)
    def collect(self, level):
        self.collected.append(level)
    def disable(self):
        pass

def make():
    fake = FakeGc()
    garbage_collection.gc = fake
    printer = FakePrinter()
    garbage_collection.GarbageCollection(FakeConfig(printer))
    return printer, fake

def test_outside_a_homing_move_a_due_full_collection_runs():
    printer, fake = make()
    printer.reactor.idle(100., 100.)
    assert fake.collected == [2], fake.collected

def test_during_a_homing_move_only_the_young_generation_is_collected():
    printer, fake = make()
    printer.send_event("homing:homing_move_begin", None)
    printer.reactor.idle(100., 100.)
    assert fake.collected == [0], fake.collected

def test_after_the_move_full_collections_resume():
    printer, fake = make()
    printer.send_event("homing:homing_move_begin", None)
    printer.send_event("homing:homing_move_end", None)
    printer.reactor.idle(100., 100.)
    assert fake.collected == [2], fake.collected

if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
    print("ok: %d tests" % (len(tests),))
