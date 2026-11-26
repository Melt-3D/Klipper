# Stall detection during normal moves using the DIAG pin of TMC2209 drivers
#
# Copyright (C) 2026  Juraj Minaric <>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# A stall is reported to the console and, if "action" is set to stop,
# the printer is also halted with an emergency stop (shutdown).
#
# [stall_monitor]
# min_velocity:
#   Stepper speed (in mm/s) below which the driver does not signal a
#   stall (TCOOLTHRS). Either one value for all steppers or one value
#   per entry in "steppers". This parameter must be provided.
# #steppers:
#   Comma separated list of steppers to watch. The default is every
#   stepper whose [tmc2209] section has a diag_pin.
# #mode: off
#   off        - nothing is reported
#   guarded    - only GUARDED_MOVE commands are watched
#   continuous - every move is watched
# #action: report
#   report - a stall is only reported to the console
#   stop   - a stall is reported and the printer is shut down, which
#            halts all motion and turns the heaters off
#
# SET_STALL_MONITOR [MODE=<off|guarded|continuous>] [ACTION=<report|stop>]
#                   [MIN_VELOCITY=<mm/s> [STEPPER=<name>]]
# GUARDED_MOVE [X=<pos>] [Y=<pos>] [Z=<pos>] [F=<mm/min>]
#
# The stall threshold is the driver_SGTHRS of each [tmc2209] section.
# The drivers run in stealthChop while they are watched, as StallGuard
# does not work in spreadCycle.
import logging
from . import tmc, homing

MODES = ['off', 'guarded', 'continuous']
ACTIONS = ['report', 'stop']

# How often a guarded move samples the DIAG pin
GUARD_REST_TIME = .00025
# Stepper speed is averaged over this time leading up to a stall
VELOCITY_WINDOW = .025
# Minimum time between two console reports of one stepper
REPORT_INTERVAL = 1.
# DIAG is ignored this long after a homing move (which ends in a stall)
HOMING_SETTLE_TIME = .5

# Driver fields changed while watching, in the order they are written
WATCH_FIELDS = ["tpwmthrs", "en_spreadcycle", "tcoolthrs"]

class MonitoredStepper:
    def __init__(self, config, monitor, name, min_velocity):
        printer = config.get_printer()
        self.monitor = monitor
        self.name = name
        self.min_velocity = min_velocity
        self.stepper = None
        self.stall_count = self.suppressed = 0
        self.next_report_time = 0.
        self.saved_fields = None
        self.suspended = False
        # Lookup the driver
        tmc_name = "tmc2209 %s" % (name,)
        if not config.has_section(tmc_name):
            raise config.error("stall_monitor: stepper '%s' has no [%s]"
                               " section" % (name, tmc_name))
        tmc_obj = printer.load_object(config, tmc_name)
        self.mcu_tmc = tmc_obj.mcu_tmc
        self.fields = tmc_obj.fields
        ppins = printer.lookup_object('pins')
        pin_helper = ppins.chips["tmc2209_%s" % (name.split()[-1],)]
        diag_pin = pin_helper.diag_pin
        if diag_pin is None:
            raise config.error("stall_monitor: missing diag_pin in [%s]"
                               % (tmc_name,))
        pin_helper.register_homing_callback(self._handle_tmc_homing)
        # The DIAG pin is shared with the driver's virtual endstop
        pin_params = ppins.parse_pin(diag_pin, True, True)
        ppins.allow_multi_use_pin("%s:%s" % (pin_params['chip_name'],
                                             pin_params['pin']))
        # Guarded moves use an endstop that has no steppers attached, so
        # a trigger is recorded by the mcu without halting anything
        self.guard_endstop = ppins.setup_pin('endstop', diag_pin)
        self.guard_start_time = 0.
        self.guard_completion = None
        # Continuous mode watches the pin like a button
        buttons = printer.load_object(config, 'buttons')
        buttons.register_buttons([diag_pin], self._handle_diag)
    # Driver register handling
    def _write_fields(self, values):
        reg_names = []
        for field in WATCH_FIELDS:
            if self.fields.get_field(field) == values[field]:
                continue
            self.fields.set_field(field, values[field])
            reg_name = self.fields.lookup_register(field)
            if reg_name not in reg_names:
                reg_names.append(reg_name)
        for reg_name in reg_names:
            self.mcu_tmc.set_register(reg_name, self.fields.registers[reg_name])
    def apply_fields(self):
        if self.saved_fields is None:
            self.saved_fields = {f: self.fields.get_field(f)
                                 for f in WATCH_FIELDS}
        tcoolthrs = tmc.TMCtstepHelper(self.mcu_tmc, self.min_velocity,
                                       pstepper=self.stepper)
        # A tcoolthrs of zero would disable the stall output
        self._write_fields({"tpwmthrs": 0, "en_spreadcycle": 0,
                            "tcoolthrs": max(1, tcoolthrs)})
    def restore_fields(self):
        if self.saved_fields is None:
            return
        saved_fields = self.saved_fields
        self.saved_fields = None
        self._write_fields(saved_fields)
    def _handle_tmc_homing(self, is_begin):
        # Sensorless homing on this driver must use the driver's own
        # settings (a homing move may be slower than min_velocity)
        if is_begin:
            self.suspended = self.saved_fields is not None
            self.restore_fields()
        elif self.suspended:
            self.suspended = False
            self.apply_fields()
    # Stall reporting
    def calc_velocity(self, print_time):
        start_time = max(0., print_time - VELOCITY_WINDOW)
        steps = (self.stepper.get_past_mcu_position(print_time)
                 - self.stepper.get_past_mcu_position(start_time))
        return abs(steps) * self.stepper.get_step_dist() / VELOCITY_WINDOW
    def _handle_diag(self, eventtime, state):
        if not state or not self.monitor.is_watching(eventtime):
            return
        print_time = self.stepper.get_mcu().estimated_print_time(eventtime)
        velocity = self.calc_velocity(print_time)
        if not velocity:
            # DIAG without commanded movement is a driver error, not a stall
            return
        self.stall_count += 1
        self.monitor.apply_action(self.name)
        if eventtime < self.next_report_time:
            # DIAG can pulse on every full step of a stall
            self.suppressed += 1
            return
        context = "continuous"
        if self.suppressed:
            context += ", %d more since the last report" % (self.suppressed,)
        self.suppressed = 0
        self.next_report_time = eventtime + REPORT_INTERVAL
        self.monitor.report(self.name, print_time, velocity, context)
    # Guarded move handling
    def guard_start(self, print_time):
        self.guard_start_time = print_time
        self.guard_completion = completion = self.guard_endstop.home_start(
            print_time, homing.ENDSTOP_SAMPLE_TIME,
            homing.ENDSTOP_SAMPLE_COUNT, GUARD_REST_TIME)
        reactor = self.monitor.printer.get_reactor()
        reactor.register_callback(lambda e: self._guard_wait(completion))
    def _guard_wait(self, completion):
        # Only the first stall of a guarded move is seen
        printer = self.monitor.printer
        is_failure = completion.wait()
        if (is_failure or self.guard_completion is not completion
            or printer.is_shutdown()):
            # Not a stall: lost communication, end of the move or shutdown
            return
        eventtime = printer.get_reactor().monotonic()
        print_time = self.stepper.get_mcu().estimated_print_time(eventtime)
        self.stall_count += 1
        self.monitor.apply_action(self.name)
        self.monitor.report(
            self.name, print_time, self.calc_velocity(print_time),
            "guarded move, %.3fs after its start"
            % (max(0., print_time - self.guard_start_time),))
    def guard_end(self, end_time):
        self.guard_completion = None
        self.guard_endstop.home_wait(end_time)

class StallMonitor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.motion_report = None
        self.homing_moves = 0
        self.homing_end_time = 0.
        self.mode = config.getchoice('mode', MODES, 'off')
        self.action = config.getchoice('action', ACTIONS, 'report')
        names = config.getlist('steppers', None)
        if names is None:
            names = [" ".join(s.get_name().split()[1:])
                     for s in config.get_prefix_sections('tmc2209 ')
                     if s.get('diag_pin', None) is not None]
            if not names:
                raise config.error(
                    "stall_monitor: no [tmc2209] section has a diag_pin")
        velocities = config.getfloatlist('min_velocity')
        if len(velocities) == 1:
            velocities = velocities * len(names)
        if len(velocities) != len(names) or min(velocities) < 0.:
            raise config.error(
                "stall_monitor: min_velocity must be one value, or one value"
                " per stepper, and not negative")
        self.steppers = [MonitoredStepper(config, self, name, velocity)
                         for name, velocity in zip(names, velocities)]
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:ready",
                                            self._handle_ready)
        self.printer.register_event_handler("homing:homing_move_begin",
                                            self._handle_homing_move_begin)
        self.printer.register_event_handler("homing:homing_move_end",
                                            self._handle_homing_move_end)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('SET_STALL_MONITOR', self.cmd_SET_STALL_MONITOR,
                               desc=self.cmd_SET_STALL_MONITOR_help)
        gcode.register_command('GUARDED_MOVE', self.cmd_GUARDED_MOVE,
                               desc=self.cmd_GUARDED_MOVE_help)
    def _handle_connect(self):
        self.motion_report = self.printer.lookup_object('motion_report')
        force_move = self.printer.lookup_object('force_move')
        for mstepper in self.steppers:
            mstepper.stepper = force_move.lookup_stepper(mstepper.name)
    def _handle_ready(self):
        if self.mode != 'continuous':
            return
        for mstepper in self.steppers:
            try:
                mstepper.apply_fields()
            except self.printer.command_error as e:
                # Like the tmc code, tolerate a driver without power; the
                # registers are sent again when the motor is enabled
                logging.info("stall_monitor: %s not configured: %s",
                             mstepper.name, str(e))
    # A homing move ends in an intended stall, so nothing is reported
    def _handle_homing_move_begin(self, hmove):
        self.homing_moves += 1
    def _handle_homing_move_end(self, hmove):
        self.homing_moves -= 1
        self.homing_end_time = self.reactor.monotonic()
    def is_watching(self, eventtime):
        return (self.mode == 'continuous' and not self.homing_moves
                and eventtime > self.homing_end_time + HOMING_SETTLE_TIME)
    def apply_action(self, name):
        if self.action == 'stop':
            self.printer.invoke_shutdown("Stall detected on %s" % (name,))
    def report(self, name, print_time, velocity, context):
        where = "toolhead position unknown"
        dtrapq = self.motion_report.trapqs.get('toolhead')
        if dtrapq is not None:
            pos, velocity_at_pos = dtrapq.get_trapq_position(print_time)
            if pos is not None:
                where = "toolhead at X%.2f Y%.2f Z%.2f" % tuple(pos)
        self.printer.lookup_object('gcode').respond_info(
            "Stall detected on %s (%s): %s, stepper speed %.1f mm/s"
            % (name, context, where, velocity))
    def get_status(self, eventtime):
        return {'mode': self.mode, 'action': self.action,
                'stall_counts': {s.name: s.stall_count for s in self.steppers}}
    def _get_choice(self, gcmd, name, choices):
        value = gcmd.get(name, None)
        if value is None:
            return None
        if value.lower() not in choices:
            raise gcmd.error("%s must be one of: %s"
                             % (name, ", ".join(choices)))
        return value.lower()
    cmd_SET_STALL_MONITOR_help = "Select the stall detection mode " \
                                 "[MODE=<off|guarded|continuous>] " \
                                 "[ACTION=<report|stop>] " \
                                 "[MIN_VELOCITY=<mm/s> [STEPPER=<name>]]"
    def cmd_SET_STALL_MONITOR(self, gcmd):
        mode = self._get_choice(gcmd, 'MODE', MODES)
        action = self._get_choice(gcmd, 'ACTION', ACTIONS)
        min_velocity = gcmd.get_float('MIN_VELOCITY', None, minval=0.)
        steppers = self.steppers
        name = gcmd.get('STEPPER', None)
        if name is not None:
            steppers = [s for s in self.steppers if s.name == name]
            if not steppers:
                raise gcmd.error("Stepper '%s' is not in stall_monitor"
                                 % (name,))
        if action is not None:
            self.action = action
        if mode is not None or min_velocity is not None:
            # Driver registers are only changed at standstill
            self.printer.lookup_object('toolhead').wait_moves()
            if mode is not None:
                self.mode = mode
            if min_velocity is not None:
                for mstepper in steppers:
                    mstepper.min_velocity = min_velocity
            for mstepper in self.steppers:
                if self.mode == 'continuous':
                    mstepper.apply_fields()
                else:
                    mstepper.restore_fields()
        msg = ["Stall monitor mode: %s, action: %s"
               % (self.mode, self.action)]
        for mstepper in self.steppers:
            msg.append("%s: min_velocity %.1f mm/s, %d stalls detected"
                       % (mstepper.name, mstepper.min_velocity,
                          mstepper.stall_count))
        gcmd.respond_info("\n".join(msg))
    cmd_GUARDED_MOVE_help = "G1 style move that is watched for stalls " \
                            "when the stall monitor is in guarded mode " \
                            "[X=<pos>] [Y=<pos>] [Z=<pos>] [F=<mm/min>]"
    def cmd_GUARDED_MOVE(self, gcmd):
        params = {axis: gcmd.get_float(axis)
                  for axis in "XYZ" if gcmd.get(axis, None) is not None}
        if not params:
            raise gcmd.error("GUARDED_MOVE requires at least one of X, Y, Z")
        speed = gcmd.get_float('F', None, above=0.)
        if speed is not None:
            params['F'] = speed
        gcode = self.printer.lookup_object('gcode')
        gcode_move = self.printer.lookup_object('gcode_move')
        g1_gcmd = gcode.create_gcode_command("G1", "G1", params)
        if self.mode != 'guarded':
            gcode_move.cmd_G1(g1_gcmd)
            return
        toolhead = self.printer.lookup_object('toolhead')
        # Driver registers are only changed at standstill
        toolhead.wait_moves()
        armed = []
        try:
            for mstepper in self.steppers:
                mstepper.apply_fields()
            print_time = toolhead.get_last_move_time()
            for mstepper in self.steppers:
                mstepper.guard_start(print_time)
                armed.append(mstepper)
            toolhead.dwell(homing.HOMING_START_DELAY)
            gcode_move.cmd_G1(g1_gcmd)
        finally:
            # Nothing can (or needs to) be cleaned up after a shutdown
            if not self.printer.is_shutdown():
                self._guard_finish(toolhead, armed)
    def _guard_finish(self, toolhead, armed):
        try:
            # Stalls are handled as they happen while the move finishes
            end_time = toolhead.get_last_move_time()
            toolhead.wait_moves()
            for mstepper in armed:
                try:
                    mstepper.guard_end(end_time)
                except self.printer.command_error as e:
                    self.printer.lookup_object('gcode').respond_info(
                        "Stall monitor lost track of %s: %s"
                        % (mstepper.name, str(e)))
        finally:
            for mstepper in self.steppers:
                mstepper.restore_fields()

def load_config(config):
    return StallMonitor(config)
