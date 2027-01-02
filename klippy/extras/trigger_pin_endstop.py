# Copyright (C) 2025 Antiriad <mail.antiriad@gmail.com>
# A probe endstop for boards that wire the sensor MCU's trigger to another
# MCU's endstop input (Anycubic Kobra S1 / Kobra X toolheads). The sensor's
# trigger_analog still arms, filters and decides the touch; on a trigger it
# raises its output line (trigger_analog_config_output), and the steppers
# stop on that line as an ordinary endstop on their own MCU - no round trip
# through the host, and an MCU that only accepts local endstops (the Kobra X
# motor link) can home through it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

class TriggerPinEndstop:
    """MCU_endstop interface over a trigger_analog and the endstop that reads
    its output line. Steppers attach to the endstop; the trigger_analog runs
    beside it so its errors (raw range, sensor timeout) are reported. Both
    objects are owned by the caller; reactor thread only."""
    def __init__(self, mcu_trigger_analog, mcu_endstop):
        self._trigger = mcu_trigger_analog
        self.mcu_endstop = mcu_endstop
    def get_mcu(self):
        return self.mcu_endstop.get_mcu()
    def add_stepper(self, stepper):
        self.mcu_endstop.add_stepper(stepper)
    def get_steppers(self):
        return self.mcu_endstop.get_steppers()
    def get_dispatch(self):
        # The stepper side, for code that attaches steppers by dispatch
        return self
    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        # The trigger first: its home command releases the output line
        # before the endstop starts sampling it.
        self._trigger.home_start(print_time, sample_time, sample_count,
                                 rest_time, triggered)
        return self.mcu_endstop.home_start(print_time, sample_time,
                                           sample_count, rest_time, triggered)
    def home_wait(self, home_end_time):
        try:
            trigger_time = self.mcu_endstop.home_wait(home_end_time)
        except Exception:
            # The endstop's own error wins; the trigger_analog still has to
            # stop, or it stays armed with the line raised.
            try:
                self._trigger.home_wait(home_end_time)
            except Exception:
                pass
            raise
        # Stops the trigger_analog and releases the line; raises the sensor's
        # error if that is what raised the line.
        self._trigger.home_wait(home_end_time)
        return trigger_time
    def query_endstop(self, print_time):
        return self.mcu_endstop.query_endstop(print_time)
