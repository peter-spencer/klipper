# G Code Support for Hexapod Kinematics
#
# Copyright (C) 2026  Peter Spencer <peter@quantized.art>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import chelper, logging, inspect, ast

class HexapodGCode:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')

        handlers = [func for func in inspect.getmembers(self)
                    if func[0].startswith('gcode_')]

        for handler in handlers:
            func = handler[1]
            cmd = handler[0].removeprefix('gcode_')
            desc = inspect.getdoc(handler[1])
            self.gcode.register_command(cmd, func, False, desc)

    def gcode_FINISH_ROTATION_MOVE(self, gcmd):
        """Finishes a rotation move and updates stepper kinematics"""

        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            raise gcmd.error("Printer not ready")
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()

        ffi_main, ffi_lib = chelper.get_ffi()
        for stepper in kin.get_steppers():
            sk = stepper.get_stepper_kinematics()
            ffi_lib.hexapod_stepper_finish_rotation_move(sk);

    def gcode_GET_HEXAPOD_POSITION(self, gcmd):
        """Returns the 6D position of the printer."""

        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            raise gcmd.error("Printer not ready")
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()

        cinfo = [(s.get_name(), s.get_commanded_position()) for s in steppers]
        kinfo = zip("XYZABC", kin.calc_position(dict(cinfo)))

        pos = " ".join(["%s:%.6f" % (a, v) for a, v in kinfo])

        axis_map = {'X':0, 'Y': 1, 'Z': 2, 'E': 3}
        extra_axes = toolhead.get_extra_axes()
        for index, ea in enumerate(extra_axes):
            if ea is None:
                continue
            gcode_id = ea.get_axis_gcode_id()
            if (gcode_id is None or len(gcode_id) != 1 or not gcode_id.isupper()
                or gcode_id in axis_map or gcode_id in "FN"):
                continue
            axis_map[gcode_id] = index

        tpos_all = toolhead.get_position()
        tpos_names = axis_map.keys()
        tpos_values = [tpos_all[i] for i in axis_map.values()]

        toolhead_pos = " ".join(["%s:%.6f" % (a, v) for a, v in zip(
                    tpos_names, tpos_values)])

        gcmd.respond_info("kinematic: %s\ntoolhead: %s" % (pos, toolhead_pos))

    def gcode_GET_GEOMETRY(self, gcmd):
        """Returns the current printer geometry information."""
        
        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            raise gcmd.error("Printer not ready")
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()

        # # Get current z-offset
        # cinfo = [(s.get_name(), s.get_commanded_position()) for s in steppers]
        # z_pos = kin.calc_position(dict(cinfo))[2]

        response = ""

        for i in range(len(steppers)):
            response += f"{steppers[i].get_name()}: " \
                + f"tower_X:{kin.towers[i][0]} tower_Y:{kin.towers[i][1]} tower_Z:{kin.towers[i][2]} " \
                + f"arm_length:{kin.arm_lengths[i]} " \
                + f"joint_X:{kin.joints[i][0]} joint_Y:{kin.joints[i][1]} joint_Z:{kin.joints[i][2]} \n"

        gcmd.respond_info(response)

    def gcode_SET_GEOMETRY(self, gcmd):
        """Set printer geometry ready to be saved to the config file"""

        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            raise gcmd.error("Printer not ready")
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()
        config = self.printer.lookup_object('configfile')
        
        info = {}

        args = {'STEPPER': 1, 'TOWER': 3, 'EFFECTOR': 3, 'ARM_LENGTH': 1}
        for name, count in args.items():
            data = gcmd.get(name, None)
            if data is None:
                continue
            try:
                if name == 'STEPPER':
                    if data in [stepper.get_name() for stepper in steppers]:
                        parts = data
                        count = len(parts)
                    else:
                        raise gcmd.error("Invalid stepper name '%s'" % (data))
                else:
                    parts = list(map(float, data.split(',')))
            except:
                raise gcmd.error("Unable to parse parameter '%s'" % (name,))
            if len(parts) != count:
                raise gcmd.error("Parameter '%s' must have %d values"
                                    % (name, count))
            info[name] = parts
            logging.info("SET_GEOMETRY %s = %s", name, parts)

        if 'STEPPER' not in info:
            raise gcmd.error("The stepper to configure must be specified with STEPPER=<stepper_name>")

        if 'ARM_LENGTH' in info:
            if info['ARM_LENGTH'][0] <= 0.0:
                raise gcmd.error("The ARM_LENGTH cannot be zero or negative")

            config.set(info['STEPPER'], 'arm_length', info['ARM_LENGTH'][0])

        if 'TOWER' in info:
            x,y,z = info['TOWER']
            config.set(info['STEPPER'], 'tower_x', x)
            config.set(info['STEPPER'], 'tower_y', y)
            config.set(info['STEPPER'], 'tower_z', z)

        if 'EFFECTOR' in info:
            x,y,z = info['EFFECTOR']
            config.set(info['STEPPER'], 'effector_x', x)
            config.set(info['STEPPER'], 'effector_y', y)
            config.set(info['STEPPER'], 'effector_z', z)

        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config file\n"
            "with these parameters and restart the printer.")

def load_config(config):
    return HexapodGCode(config)