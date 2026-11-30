# Code for handling the kinematics of a Gough-Stewart mechanism driven by linear slides
#
# Copyright (C) 2026 Peter Spencer <peter@quantized.art>
# Initially derived from delta.py by Kevin O'Connor
#
# TODO:
#  - Add a safety net for the Newton solver to stop it trying mathematically impossible solutions, or going out of bounds at all
#  - check_move() to be improved
#  - Is it worthwhile to have a more rigorous stepper speed check and movement slowing?
#  - longer term: DYNAMIC ROTATIONS (extra axes, iterative solver access?, accessible print areas and checks)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import chelper, math, logging
import stepper, mathutil

from toolhead import Move as ToolheadMoveObject

# delay import until configuration time
np = None
scipy = None

# Slow moves once the ratio of tower to XY movement exceeds SLOW_RATIO
SLOW_RATIO = 3.

class HexapodKinematics:
    def __init__(self, toolhead, config):
        try:
            global np
            import numpy as np
        except:
            raise config.error("Hexapod kinematics requires the NumPy module")
        try:
            global scipy
            import scipy
        except:
            raise config.error("Hexapod kinematics requires the SciPy module")

        # Remember the toolhead and config
        self.toolhead = toolhead
        self.config = config
        self.stepper_configs = [config.getsection('stepper_' + a) for a in 'abcdef']

        # Parameters for the Forward Kinematics numerical solver
        self.solver_max_iterations = config.getint('solver_max_iterations', 100, minval=1)
        self.solver_convergence = config.getfloat('solver_max_iterations', 1e-5, minval=1e-12)

        # Setup the 3D printer geometry
        self._calculate_tower_rails()
        self._calculate_effector_joints()
        self._calculate_endstops()
        
        # Setup extra axes for rotation control via G1 G-code commands
        self.rotation_axes = [ HexapodRotationAxis(self, id) for id in 'ABC' ]

        # Wait for everything to load so that Toolhead is ready to accept extra axes
        config.get_printer().register_event_handler("klippy:mcu_identify", self._add_extra_axes)

        # Setup the iterative solver for determining stepper pulse timing
        self._setup_iterative_solver()

        # Setup boundary checks
        self.need_home = True
        self.limit_xy2 = -1.
        self.max_z = min(self.endstops)
        self.min_z = config.getfloat('minimum_z_position', 0, maxval=self.max_z)
        self.home_position = tuple(self._actuator_to_cartesian(self.abs_endstops))

        # Calculate the highest Z where the full range of XY motion is possible.
        # In a linear delta design, this is when the steppers are at the top of
        # their range, and an arm is directly downwards.
        # For the Gough/Stewart/Hexapod robot, it is a bit more complex:
        #   - The arms are not vertically downward (I think, not sure) at the limit?
        #   - Probably still a reasonable approximation for a limit - CHECK THIS!
        #   - Need calculation with effector level, and accounting for rotations?
        self.limit_z = min([ep - arm for ep, arm in zip(self.abs_endstops, self.arm_lengths)])
        
        logging.info(
            "Hex max build height %.2fmm (radius tapered above %.2fmm)"
            % (self.max_z, self.limit_z))
        
        # Get the shortest arm's length and squared-length.
        self.min_arm_length = min_arm_length = min(self.arm_lengths)
        self.min_arm2 = min_arm_length**2
        
        # Find the point where an XY move could result in excessive
        # tower movement
        half_min_step_dist = min([r.get_steppers()[0].get_step_dist() for r in self.rails]) * .5

        def ratio_to_xy(ratio):
            return (ratio * math.sqrt(min_arm_length**2 / (ratio**2 + 1.) - half_min_step_dist**2) + half_min_step_dist - self.radius)

        self.slow_xy2 = ratio_to_xy(SLOW_RATIO)**2
        self.very_slow_xy2 = ratio_to_xy(2. * SLOW_RATIO)**2
        self.max_xy2 = min(self.print_radius, min_arm_length - self.radius, ratio_to_xy(4. * SLOW_RATIO))**2
        max_xy = math.sqrt(self.max_xy2)

        logging.info("Hex max build radius %.2fmm (moves slowed past %.2fmm and %.2fmm)" % (max_xy, math.sqrt(self.slow_xy2), math.sqrt(self.very_slow_xy2)))

        # Set minium and maximum axes positions to define allowed build volume
        self.axes_min = self.toolhead.Coord((-max_xy, -max_xy, self.min_z))
        self.axes_max = self.toolhead.Coord((max_xy, max_xy, self.max_z))

        # Why was this here? What did it do?
        # self.set_position([0., 0., 0.], "")


    # Add extra axes to the Toolhead for control over 
    def _add_extra_axes(self):
        for rotation in self.rotation_axes:
            self.toolhead.add_extra_axis(rotation, rotation.commanded_pos)
            rotation.toolhead_axis_id = len(self.toolhead.extra_axes) + 2
            
    def _setup_iterative_solver(self):
        ffi_main, ffi_lib = chelper.get_ffi()

        # Setup the iterative solver (for converting XYZ move into stepper movements)
        for r, a, t, es, j in zip(self.rails, self.arm2, self.towers, self.abs_endstops, self.joints):
            r.setup_itersolve('hexapod_stepper_alloc', a, t[0], t[1], t[2], j[0], j[1], j[2])
        
        # Setup trapezoidal generator / look-ahead queue
        for s in self.get_steppers():
            s.set_trapq(self.toolhead.get_trapq())

    def _calculate_endstops(self):
        # Calculate the absolute position of each endstop. The normal endstop is the
        # height of the nozzle above the heated bed (in mm), the absolute endstop is
        # that stepper's position along its rail when homed.
        self.endstops = [rail.get_homing_info().position_endstop for rail in self.rails]
        self.abs_endstops = [self._cartesian_to_actuator((0., 0., endstop - tower[2], 0., 0., 0.), arm2, tower, joint)
                                for endstop, arm2, tower, joint in zip(self.endstops, self.arm2, self.towers, self.joints)]

        # Minimum position the steppers can go down to
        default_position_range = self.stepper_configs[0].getfloat('position_range')
        default_max_velocity = self.stepper_configs[0].getfloat('max_rail_velocity', self.max_velocity)
        default_max_accel = self.stepper_configs[0].getfloat('max_rail_accel', self.max_accel)
        self.position_min = []
        self.max_rail_velocity = []
        self.max_rail_accel = []
        for sconfig, abs_endstop in zip(self.stepper_configs, self.abs_endstops):
            self.max_rail_velocity.append(sconfig.getfloat('max_rail_velocity', default_max_velocity))
            self.max_rail_accel.append(sconfig.getfloat('max_rail_accel', default_max_accel))
            self.position_min.append(abs_endstop - sconfig.getfloat('position_range', default_position_range))

        logging.info("Absolute endstop positions: %.2f, %.2f, %.2f, %.2f, %.2f, %.2f mm"
                        % (self.abs_endstops[0],self.abs_endstops[1],self.abs_endstops[2],
                        self.abs_endstops[3],self.abs_endstops[4],self.abs_endstops[5]))

    def _calculate_tower_rails(self):
        # Load the first rail, stepper_a
        rail_a = stepper.LookupMultiRail(self.stepper_configs[0], need_position_minmax = False)

        # There must be an endstop specified for at least this first rail,
        # this will be the default endstop for the other rails.
        default_endstop = rail_a.get_homing_info().position_endstop

        # Load the rest of the rails
        self.rails = [rail_a] + [stepper.LookupMultiRail(stepper_config, need_position_minmax = False,
            default_position_endstop=default_endstop) for stepper_config in self.stepper_configs[1:]]

        # Setup max velocity
        self.max_velocity, self.max_accel = self.toolhead.get_max_velocity()
        self.max_z_velocity = self.config.getfloat('max_z_velocity', self.max_velocity, above=0., maxval=self.max_velocity)
        self.max_z_accel = self.config.getfloat('max_z_accel', self.max_accel, above=0., maxval=self.max_accel)
        
        # Read radius and arm lengths
        self.radius = self.config.getfloat('delta_radius', above=0.)
        self.print_radius = self.config.getfloat('print_radius', self.radius, above=0.)
        arm_length_a = self.stepper_configs[0].getfloat('arm_length', above=self.radius)
        self.arm_lengths = [sconfig.getfloat('arm_length', arm_length_a, above=self.radius) for sconfig in self.stepper_configs]

        # Store the squared length of the printer's arms to save on calculation time
        self.arm2 = np.square(self.arm_lengths)
        
        # Determine tower locations in cartesian space
        # First get simple or default spacings
        a = self.config.getfloat('tower_pair_start', 210.)                 # Angle of the centre of the first pair (angle in degrees)
        b = self.config.getfloat('tower_pair_spacing', 120., above=0.)     # Spacing between centre of each pair (angle in degrees)
        c = self.config.getfloat('tower_pair_gap', 20., above=0.) / 2      # Gap between each pair (angle in degrees)
        default_tower_angles = [ (a-c)%360.0, (a+c)%360.0, (a+b-c)%360.0, (a+b+c)%360.0, (a+2*b-c)%360.0, (a+2*b+c)%360.0 ]

        # Now calculate the specific angles and positions of the towers
        # Override positions with (X,Y,Z) coordinates if they're given
        self.angles = [sconfig.getfloat('angle', angle)
                        for sconfig, angle in zip(self.stepper_configs, default_tower_angles)]
        self.towers = [(sconfig.getfloat('tower_x',math.cos(math.radians(angle)) * self.radius),
                        sconfig.getfloat('tower_y',math.sin(math.radians(angle)) * self.radius),
                        sconfig.getfloat('tower_z',0.0))
                        for sconfig, angle in zip(self.stepper_configs, default_tower_angles)]

        # logging.info(
        #             "Axis tower angles: %.2f, %.2f, %.2f, %.2f, %.2f, %.2f degrees"
        #             % (self.angles[0],self.angles[1],self.angles[2],self.angles[3],self.angles[4],self.angles[5]))

    def _calculate_effector_joints(self, offset_angle = 0):
        self.offset_angle = offset_angle

        # Determine joint locations on the effector
        effector_radius = self.config.getfloat('effector_radius', above=0.)   # Radius of the circle of joints on the effector (distance in mm)
        effector_z = self.config.getfloat('effector_z', 0.)                   # Height offset of the joints on the effector (displacement in mm)
        a = self.config.getfloat('effector_pair_start', 150.) + offset_angle  # Angle of the centre of the first pair (angle in degrees)
        b = self.config.getfloat('effector_pair_spacing', 120., above=0.)     # Spacing between centre of each pair (angle in degrees)
        c = self.config.getfloat('effector_pair_gap', 10., above=0.) * .5     # Gap between each pair (angle in degrees)
        default_joint_angles = [ (a+c)%360.0, (a+b-c)%360.0, (a+b+c)%360.0, (a+2*b-c)%360.0, (a+2*b+c)%360.0, (a-c)%360.0 ]

        # Now calculate the specific angles and positions of the towers
        # Override positions with (X,Y,Z) coordinates if they're given
        joint_angles = [sconfig.getfloat('effector_angle', angle)
                        for sconfig, angle in zip(self.stepper_configs, default_joint_angles)]
        self.joints = [(sconfig.getfloat('effector_x', math.cos(math.radians(angle)) * effector_radius),
                        sconfig.getfloat('effector_y', math.sin(math.radians(angle)) * effector_radius),
                        sconfig.getfloat('effector_z', effector_z))
                        for sconfig, angle in zip(self.stepper_configs, joint_angles)]

        # logging.info(
        #             "Effector joint angles: %.2f, %.2f, %.2f, %.2f, %.2f, %.2f degrees"
        #             % (joint_angles[0],joint_angles[1],joint_angles[2],joint_angles[3],joint_angles[4],joint_angles[5]))

    # Get the stepper motor positions    
    def get_steppers(self):
        return [s for rail in self.rails for s in rail.get_steppers()]

    # Set the stepper motor positions
    def set_position(self, newpos, homing_axes):
        for rail in self.rails:
            rail.set_position(newpos)
        self.limit_xy2 = -1.
        if homing_axes == "xyz":
            self.need_home = False


    ######  Inverse Kinematics  ######

    # Return a stepper position for the given coordinates, arm length,
    # tower position, and joint position at the specified coordinates
    def _cartesian_to_actuator(self, coordinates, arm2, tower, joint):
        # 2D position without orientation
        tx, ty, tz = tower

        # 3D positions without orientation
        x, y, z, a, b, c = coordinates

        r = scipy.spatial.transform.Rotation.from_euler('zyx', [c,b,a], degrees=True)

        jx, jy, jz = r.apply(joint)

        return float(np.sqrt(arm2 - (tx - jx - x)**2 
                              - (ty - jy - y)**2) + tz + jz + z)

    # Return a list of stepper positions for the given effector coordinates
    def calc_actuator(self, coordinates):
        return [self._cartesian_to_actuator(coordinates, arm2, tower, joint)
                for arm2, tower, joint in zip(self.arm2, self.towers, self.joints)]

    ######  Forward Kinematics  ######
    
    # Calculate the cartesian (X,Y,Z,A,B,C) position and orientation of the effector
    # from the positions of the stepper motors
    def calc_position(self, stepper_positions):
        spos = [stepper_positions[rail.get_name()] for rail in self.rails]
        return self._actuator_to_cartesian(spos)

    # Get the Jacobian matrix for change in stepper positions as a function of effector coordinates
    # Coordinates is a list or tuple of 3 floats for X,Y,Z coordinates and A,B,C Euler angles, while
    # delta_position is half of the amount of displacement for calculating the derivatives.
    def get_jacobian(self, coordinates):
        return self.get_analytical_jacobian(coordinates)

    def get_numerical_jacobian(self, coordinates, delta_position = 0.001, delta_rotation = 0.001):
        coordinates = np.array(coordinates)
                
        # Declare the matrix for the result
        jacT = np.ones(shape=(6,6))

        # Numerically calculate the derivative
        for axis in range(6):
            delta = [0,0,0,0,0,0]
            if axis < 3:
                delta[axis] = delta_position
            else:
                delta[axis] = delta_rotation

            positive = np.array(self.calc_actuator(coordinates + delta))
            negative = np.array(self.calc_actuator(coordinates - delta))

            jacT[axis,:] = (positive-negative) / (2*delta[axis])

        return jacT.T

    # Analytical Jacobian matrix
    def get_analytical_jacobian(self, coordinates):
        # Expand coordinates for clarity, z is not used in this geometry
        x,y,_,a,b,c = coordinates
        
        # Declare the matrix for the result
        jac = np.ones(shape=(6,6))

        # Define rotations needed
        rotA = scipy.spatial.transform.Rotation.from_euler('X', [a], degrees=True)
        rotB = scipy.spatial.transform.Rotation.from_euler('XY', [a,b], degrees=True)
        rotC = scipy.spatial.transform.Rotation.from_euler('XYZ', [a,b,c], degrees=True)

        # Define rotated axes
        ra = rotA.apply([1,0,0])
        rb = rotB.apply([0,1,0])
        rc = rotC.apply([0,0,1])

        for i, tower, arm2, joint in zip(range(6), self.towers, self.arm2, self.joints):
            tx,ty,_ = tower
            j = rotC.apply(joint)

            # The vector of the arm projected onto the (x,y) plane
            arm = [tx - j[0] - x, ty - j[1] - y, 0.0]

            # Add in the component of the vertical height of the arm
            arm[2] = np.sqrt(arm2 - arm[0]**2 - arm[1]**2)

            # Derivative of the vertical component of the arm vector
            # with respect to coordinates and joint positions
            darm_dx = 2*arm[0]/arm[2]
            darm_dy = 2*arm[1]/arm[2]
            darm_dz = 1.0
            darm_dj = [darm_dx, darm_dy, darm_dz]

            # Derivative of joint positions with respect to rotations
            dj_da = np.pi / 180.0 * np.cross(ra,j)
            dj_db = np.pi / 180.0 * np.cross(rb,j)
            dj_dc = np.pi / 180.0 * np.cross(rc,j)

            # Derivatives of vertical component of the arm vector with
            # respect to coordinate rotations
            darm_da = np.sum(darm_dj * dj_da)
            darm_db = np.sum(darm_dj * dj_db)
            darm_dc = np.sum(darm_dj * dj_dc)

            # This actuator's line in the Jacobian matrix
            jac[i,:] = [darm_dx, darm_dy, darm_dz, darm_da, darm_db, darm_dc]

        return jac


    # Calculate the cartesian coordinates for a given set of stepper positions
    def _actuator_to_cartesian(self, spos, initial_guess=None):        
        logging.info("Forward Kinematics starting, solving for stepper positions (%.3f,%.3f,%.3f,%.3f,%.3f,%.3f) mm..."
                      % (spos[0],spos[1],spos[2],spos[3],spos[4],spos[5]))

        # If no initial guess is supplied, then assume halfway up inside the build volume
        if initial_guess is None:
            current_guess = np.array([0., 0., (self.max_z-self.min_z)/2., 0., 0. ,0.])
        else:
            current_guess = np.array(initial_guess)

        for q in range(self.solver_max_iterations):
            logging.info("Iteration %d: Current guess = (%.3f,%.3f,%.3f) mm, (%.3f,%.3f,%.3f) deg" % (q,
                current_guess[0],current_guess[1],current_guess[2],current_guess[3],current_guess[4],current_guess[5]))

            # Refine the cartesian coordinates guess using the Newton-Raphson method
            delta = np.matmul(np.linalg.inv(self.get_jacobian(current_guess))
                        , np.array(self.calc_actuator(current_guess)) - spos)
            new_guess = current_guess - delta

            # Calculate the size of the change during this iteration
            delta_abs = np.sum(np.abs(delta))
            logging.info("Delta absolute = %g: (%.3f,%.3f,%.3f) mm, (%.3f,%.3f,%.3f) deg" % (delta_abs,
                delta[0],delta[1],delta[2],delta[3],delta[4],delta[5]))

            # Test for successful convergence to stop the solver
            if delta_abs <= self.solver_convergence:
                logging.info("Convergence criterion achieved: %g < %g" % (delta_abs, self.solver_convergence))
                break
            
            # Setup for next iteration
            current_guess = new_guess
        else:
            logging.info("Forward Kinematics did not converge, achieved %g > %g after %d iterations."%(delta_abs, self.solver_convergence,self.solver_max_iterations))

        logging.info("Cartesian coordinates calculated to be (%.3f,%.3f,%.3f) mm, (%.3f,%.3f,%.3f) deg" % (
                current_guess[0],current_guess[1],current_guess[2],current_guess[3],current_guess[4],current_guess[5]))

        # Ensure that the result is in native Python float types, not NumPy
        return [float(coordinate) for coordinate in current_guess]


##########################


    # Homing the printer
    def clear_homing_state(self, clear_axes):
        # Clearing homing state for each axis individually is not implemented
        if clear_axes:
            self.limit_xy2 = -1
            self.need_home = True

    def home(self, homing_state):
        # All axes are homed simultaneously
        homing_state.set_axes([0, 1, 2])
        # Klipper natively supports only (X,Y,Z) coordinates
        forcepos = list(self.home_position)[:3]
        # This forces the Z value... It's from the Delta code so needs to be changed...
        forcepos[2] = -1.5 * math.sqrt(max(self.arm2)-self.max_xy2)

        # Set the rotational axes to the home positions
        for axis, home_angle in zip(self.rotation_axes, self.home_position[3:3+len(self.rotation_axes)]):
            self.toolhead.commanded_pos[axis.toolhead_axis_id] = home_angle
                 
        # Transform home angular coordinates from Euler angles into a SciPy Rotation object
        home_rot = scipy.spatial.transform.Rotation.from_euler('zyx', [self.home_position[5],self.home_position[4],self.home_position[3]], degrees=True)
        
        # Set the rotation of the toolhead in the stepper kinematics
        ffi_main, ffi_lib = chelper.get_ffi()
        for r, j in zip(self.rails, self.joints):
            for stepper in r.get_steppers():
                sk = stepper.get_stepper_kinematics()
                ffi_lib.hexapod_stepper_set_orientation(sk, list(home_rot.as_quat(scalar_first=True)))

        # Klipper natively supports only (X,Y,Z) coordinates
        homing_state.home_rails(self.rails, forcepos, self.home_position[:3])

    # Check that a proposed move will be possible
    def check_move(self, move: ToolheadMoveObject):
        hex_move = HexapodMove(self, move)
        
        if self.need_home:
            raise move.move_error("Must home first")

        if move.end_pos[:2] != self.home_position[:2] and (move.axes_d[0] or move.axes_d[1]):
            hex_move.check_linear_move()
        
        if move.axes_d[2]:
            # Limit Z movement speed
            z_ratio = move.move_d / abs(move.axes_d[2])
            move.limit_speed(self.max_z_velocity * z_ratio, self.max_z_accel * z_ratio)

    # Return status information
    def get_status(self, eventtime):
        return {
            'homed_axes': '' if self.need_home else 'xyz',
            'axis_minimum': self.axes_min,
            'axis_maximum': self.axes_max,
            'cone_start_z': self.limit_z,
        }

    # # Get the printer calibration
    # def get_calibration(self):
    #     stepdists = [rail.get_steppers()[0].get_step_dist() for rail in self.rails]
    #     return HexapodCalibration(self.radius, self.angles, self.arm_lengths,
    #                             self.endstops, stepdists)

class HexapodMove:
    def __init__(self, kin: HexapodKinematics, move_object: ToolheadMoveObject):
        self.kinematics = kin
        self.move_object = move_object
        self.arm_length = 0.0
        self.sign_ABC = 1.0

    def check_linear_move(self):
        for rail, arm_length, tower, raw_joint, abs_endstop, position_min, max_velocity, max_accel \
                        in zip(self.kinematics.rails,self.kinematics.arm_lengths,self.kinematics.towers,
                               self.kinematics.joints,self.kinematics.abs_endstops,self.kinematics.position_min,
                               self.kinematics.max_rail_velocity,self.kinematics.max_rail_accel):

            # Rotate the joint coordinates into their current position
            a,b,c = self.move_object.toolhead.get_position()[4:]
            r = scipy.spatial.transform.Rotation.from_euler('zyx', [c,b,a], degrees=True)
            joint = r.apply(raw_joint)
            
            # Joint <--> Tower displacment in (X,Y) plane
            x, y = tower[0]-joint[0], tower[1]-joint[1]

            # Check that none of the joints are required to be more than an arm's length away
            self.sign_ABC = 1.0
            self.arm_length = 0.0
            if self.get_XYtoMove_distance_max(x,y) > arm_length:
                raise self.move_object.move_error("Move out of range (%s arm too short)." % (rail.get_name()))

            # Switch to rail vertical position and find lowest,highest points
            self.sign_ABC = -1.0
            self.arm_length = arm_length
            if self.move_object.start_pos[2] > self.move_object.end_pos[2]:
                z_move_min, z_move_max =  self.move_object.end_pos[2], self.move_object.start_pos[2]
            else:
                z_move_min, z_move_max =  self.move_object.start_pos[2], self.move_object.end_pos[2]
            
            # Check that this rail doesn't end up below the joint height
            z_min = self.get_XYtoMove_distance_min(x,y) + joint[2]
            if z_min <= 0.0:
                raise self.move_object.move_error("Move out of range (%s below effector joint)." % (rail.get_name()))
            
            # Check that this rail doesn't hit it's minimum position
            z_min += z_move_min
            if z_min < position_min:
                raise self.move_object.move_error("Move out of range (%s below minimum position)." % (rail.get_name()))
                        
            # Check that this rail doesn't hit it's maximum position
            z_max = self.get_XYtoMove_distance_max(x,y) + z_move_max + joint[2]
            if z_max > abs_endstop:
                raise self.move_object.move_error("Move out of range (%s above maximum position)." % (rail.get_name()))
            
            # Now check the maximum velocity and acceleration of the stepper rail (the carriage that pushes the arm).
            # This is important for certain movements close to the edges of the buildplate.
            z_speed = (z_move_max - z_move_min) / self.move_object.min_move_t
            total_v = z_speed + self.get_XYtoMove_velocity_max(x,y) / self.move_object.min_move_t
            total_a = self.get_XYtoMove_acceleration_max(x,y) / self.move_object.min_move_t**2
            if total_v > max_velocity or total_a > max_accel:
                # Need to slow down the move if max velocity or max acceleration of stepper during linear move
                # exceeds the configured limits. The max acceleration here is not the same as the toolhead
                # acceleration, it is the maximum acceleration of this stepper rail while the toolhead is
                # moving at a constant linear velocity; therefore, the limit_speed() behaviour is the same
                # for both too high a velocity and too high an acceleration.
                slow_r = min([1.0, max_velocity / total_v, max_accel / total_a])
                self.move_object.limit_speed(slow_r*math.sqrt(self.move_object.max_cruise_v2),
                                             slow_r*self.move_object.accel)
            

    def A(self) -> float:
        x_move = self.move_object.axes_d[0]
        y_move = self.move_object.axes_d[1]
        return self.sign_ABC * (x_move**2 + y_move**2)

    def B(self, X: float, Y: float) -> float:
        x_move = self.move_object.axes_d[0]
        y_move = self.move_object.axes_d[1]        
        x_start = self.move_object.start_pos[0] - X
        y_start = self.move_object.start_pos[1] - Y
        return self.sign_ABC * (x_start*x_move + y_start*y_move)

    def C(self, X: float, Y: float) -> float:
        x_start = self.move_object.start_pos[0] - X
        y_start = self.move_object.start_pos[1] - Y
        return self.arm_length**2 + self.sign_ABC * (x_start**2 + y_start**2) 

    def get_XYtoMove_squared_distance(self, X: float, Y: float, move_fraction: float) -> float:
        return self.A()*move_fraction**2 + 2*self.B(X,Y)*move_fraction + self.C(X,Y)

    def get_XYtoMove_distance(self, X: float, Y: float, move_fraction: float) -> float:
        return math.sqrt(self.get_XYtoMove_squared_distance(X, Y, move_fraction))

    def get_XYtoMove_velocity(self, X: float, Y: float, move_fraction: float) -> float:
        return (self.A()*move_fraction + self.B(X,Y)) / self.get_XYtoMove_distance(X, Y, move_fraction)

    def get_XYtoMove_distance_extreme(self, X: float, Y: float) -> float:
        # Velocity drops to zero
        return -self.B(X,Y) / self.A()

    def get_XYtoMove_acceleration(self, X: float, Y: float, move_fraction: float) -> float:
        return (self.A() - self.get_XYtoMove_velocity(X, Y, move_fraction)**2) / self.get_XYtoMove_distance(X, Y, move_fraction)

    def get_XYtoMove_velocity_extreme(self, X: float, Y: float) -> float:
        # Acceleration drops to zero
        return self.B(X,Y) / self.A() - self.C(X,Y) / self.B(X,Y)

    def get_XYtoMove_acceleration_extreme(self, X: float, Y: float) -> float:
        # Jerk drops to zero, it's the same condition as when the velocity drops to zero
        return self.get_XYtoMove_distance_extreme(X,Y)

    def get_XYtoMove_distance_min(self, X: float, Y: float) -> float:
        extreme_point = self.get_XYtoMove_distance_extreme(X, Y)
        if 0.0 < extreme_point < 1.0:
            if self.get_XYtoMove_acceleration(X,Y,extreme_point) > 0.0:
                return self.get_XYtoMove_distance(X,Y,extreme_point)
        return min(self.get_XYtoMove_distance(X,Y,0.0), self.get_XYtoMove_distance(X,Y,1.0))

    def get_XYtoMove_distance_max(self, X: float, Y: float) -> float:
        extreme_point = self.get_XYtoMove_distance_extreme(X, Y)
        if 0.0 < extreme_point < 1.0:
            if self.get_XYtoMove_acceleration(X,Y,extreme_point) < 0.0:
                return self.get_XYtoMove_distance(X,Y,extreme_point)
        return max(self.get_XYtoMove_distance(X,Y,0.0), self.get_XYtoMove_distance(X,Y,1.0))

    def get_XYtoMove_velocity_max(self, X: float, Y: float, preserve_sign = False) -> float:
        return_candidates = [self.get_XYtoMove_velocity(X,Y,0.0), self.get_XYtoMove_velocity(X,Y,1.0)]
        extreme_point = self.get_XYtoMove_velocity_extreme(X, Y)
        if 0.0 < extreme_point < 1.0:
            return_candidates.append(self.get_XYtoMove_velocity(X,Y,extreme_point))
        if preserve_sign:
            return return_candidates[np.argmax(np.abs(return_candidates))]
        else:
            return max([abs(x) for x in return_candidates])
        
    def get_XYtoMove_acceleration_max(self, X: float, Y: float, preserve_sign = False) -> float:
        return_candidates = [self.get_XYtoMove_acceleration(X,Y,0.0), self.get_XYtoMove_acceleration(X,Y,1.0)]
        extreme_point = self.get_XYtoMove_acceleration_extreme(X, Y)
        if 0.0 < extreme_point < 1.0:
            return_candidates.append(self.get_XYtoMove_acceleration(X,Y,extreme_point))
        if preserve_sign:
            return return_candidates[np.argmax(np.abs(return_candidates))]
        else:
            return max([abs(x) for x in return_candidates])


    

class HexapodRotationAxis:
    def __init__(self, kinematics, gcode_id, initial_position=0.):
        self.kinematics = kinematics
        self._gcode_id = gcode_id
        self.commanded_pos = initial_position
        logging.info("Loaded Hexapod Rotation axis %s." % (self._gcode_id))

    def calc_junction(self, prev_move, move, axis_index):
        return move.max_cruise_v2

    # Called after (X,Y,Z) move has already been added to the trapezoidal queue (too late to reliably influence iterative solver).
    def process_move(self, next_move_time, move, axis_index):
        self.commanded_pos = self.kinematics.toolhead.commanded_pos[axis_index]

    def check_move(self, move: ToolheadMoveObject, axis_index: int):
        ffi_main, ffi_lib = chelper.get_ffi()

        # Get the last rotation axis in this movement
        last_axis = None
        # for i in range(4,len(self.kinematics.rotation_axes)+4):
        for ea_index,axis in enumerate(move.toolhead.extra_axes):
            if isinstance(move.toolhead.extra_axes[ea_index], HexapodRotationAxis):
                if move.axes_d[ea_index+3]:
                    last_axis = move.toolhead.extra_axes[ea_index]

        # Set up rotation if this is the last axis
        if self is last_axis:

            move._hexapod_proceed_flag = True
            if not move.is_kinematic_move:
               move._hexapod_proceed_flag = False
               raise move.move_error("Attempted rotation without (X,Y,Z) travel and this is not supported yet.")

            if move._hexapod_proceed_flag:
                for rail in self.kinematics.rails:
                    steppers = rail.get_steppers()
                    for stepper in steppers:
                        sk = stepper.get_stepper_kinematics()
                        if ffi_lib.hexapod_stepper_is_rotation_move(sk):
                            logging.info("%s: Logged last print time from move struct = %g" % (stepper.get_name(), ffi_lib.hexapod_stepper_get_last_print_time(sk)))
                            logging.info("%s: Logged last move time from move struct = %g" % (stepper.get_name(), ffi_lib.hexapod_stepper_get_last_move_timeA(sk)))
                            logging.info("%s: Logged last move time for calculation = %g" % (stepper.get_name(), ffi_lib.hexapod_stepper_get_last_move_timeB(sk)))
                            move._hexapod_proceed_flag = False

                curtime = move.toolhead.reactor.monotonic()
                est_print_time = move.toolhead.mcu.estimated_print_time(curtime)

                logging.info("Rotation move check: %g is estimated immediate print_time." % (est_print_time))

            if not move._hexapod_proceed_flag:

                # Flush the lookahead queue so that the current rotation move instruction can be cleared.
                move.toolhead.flush_step_generation()
                logging.info("Flushed lookahead queue to make way for new rotation instruction.")

                # Finalise all rotation move instructions
                for rail in self.kinematics.rails:
                    steppers = rail.get_steppers()
                    for stepper in steppers:
                        sk = stepper.get_stepper_kinematics()
                        if ffi_lib.hexapod_stepper_is_rotation_move(sk):
                            ffi_lib.hexapod_stepper_finish_rotation_move(sk)

                # Flag that the new rotation move instruction can queued up
                move._hexapod_proceed_flag = True

            if not move._hexapod_proceed_flag:

                # Reset the angles
                new_end_pos = list(move.end_pos)
                for axis in self.kinematics.rotation_axes:
                    i = axis.toolhead_axis_id
                    new_end_pos[i] = move.start_pos[i]
                move.end_pos = tuple(new_end_pos)

                raise move.move_error("Could not accept rotational move.")

            else:

                start_pos = move.start_pos[:3]
                start_rot = scipy.spatial.transform.Rotation.from_euler('zyx', [move.start_pos[6],move.start_pos[5],move.start_pos[4]], degrees=True)

                end_pos = move.end_pos[:3]
                end_rot = scipy.spatial.transform.Rotation.from_euler('zyx', [move.end_pos[6],move.end_pos[5],move.end_pos[4]], degrees=True)
                
                for rail in self.kinematics.rails:
                    steppers = rail.get_steppers()
                    for stepper in steppers:
                        sk = stepper.get_stepper_kinematics()
                        ffi_lib.hexapod_stepper_set_rotation_move(sk, list(start_pos), list(start_rot.as_quat(scalar_first=True)),
                                                        list(end_pos), list(end_rot.as_quat(scalar_first=True)), list(move.axes_r))

    def get_trapq(self):
        return self.kinematics.toolhead.get_trapq()

    def get_name(self):
        return "rotation_" + self.get_axis_gcode_id().casefold()
    
    def get_axis_gcode_id(self):
        return self._gcode_id


# # Delta parameter calibration for DELTA_CALIBRATE tool
# class HexapodCalibration:
#     def __init__(self, radius, angles, arms, endstops, stepdists):
#         self.radius = radius
#         self.angles = angles
#         self.arms = arms
#         self.endstops = endstops
#         self.stepdists = stepdists
#         # Calculate the XY cartesian coordinates of the delta towers
#         radian_angles = [math.radians(a) for a in angles]
#         self.towers = [(math.cos(a) * radius, math.sin(a) * radius)
#                        for a in radian_angles]
#         # Calculate the absolute Z height of each tower endstop
#         radius2 = radius**2
#         self.abs_endstops = [e + math.sqrt(a**2 - radius2)
#                              for e, a in zip(endstops, arms)]
#     def coordinate_descent_params(self, is_extended):
#         # Determine adjustment parameters (for use with coordinate_descent)
#         adj_params = ('radius', 'angle_a', 'angle_b',
#                       'endstop_a', 'endstop_b', 'endstop_c')
#         if is_extended:
#             adj_params += ('arm_a', 'arm_b', 'arm_c')
#         params = { 'radius': self.radius }
#         for i, axis in enumerate('abc'):
#             params['angle_'+axis] = self.angles[i]
#             params['arm_'+axis] = self.arms[i]
#             params['endstop_'+axis] = self.endstops[i]
#             params['stepdist_'+axis] = self.stepdists[i]
#         return adj_params, params
#     def new_calibration(self, params):
#         # Create a new calibration object from coordinate_descent params
#         radius = params['radius']
#         angles = [params['angle_'+a] for a in 'abc']
#         arms = [params['arm_'+a] for a in 'abc']
#         endstops = [params['endstop_'+a] for a in 'abc']
#         stepdists = [params['stepdist_'+a] for a in 'abc']
#         return HexapodCalibration(radius, angles, arms, endstops, stepdists)
#     def get_position_from_stable(self, stable_position):
#         # Return cartesian coordinates for the given stable_position
#         sphere_coords = [
#             (t[0], t[1], es - sp * sd)
#             for sd, t, es, sp in zip(self.stepdists, self.towers,
#                                      self.abs_endstops, stable_position) ]
#         return mathutil.trilateration(sphere_coords, [a**2 for a in self.arms])
#     def calc_stable_position(self, coord):
#         # Return a stable_position from a cartesian coordinate
#         steppos = [
#             math.sqrt(a**2 - (t[0]-coord[0])**2 - (t[1]-coord[1])**2) + coord[2]
#             for t, a in zip(self.towers, self.arms) ]
#         return [(ep - sp) / sd
#                 for sd, ep, sp in zip(self.stepdists,
#                                       self.abs_endstops, steppos)]
#     def save_state(self, configfile):
#         # Save the current parameters (for use with SAVE_CONFIG)
#         configfile.set('printer', 'delta_radius', "%.6f" % (self.radius,))
#         for i, axis in enumerate('abc'):
#             configfile.set('stepper_'+axis, 'angle', "%.6f" % (self.angles[i],))
#             configfile.set('stepper_'+axis, 'arm_length',
#                            "%.6f" % (self.arms[i],))
#             configfile.set('stepper_'+axis, 'position_endstop',
#                            "%.6f" % (self.endstops[i],))
#         gcode = configfile.get_printer().lookup_object("gcode")
#         gcode.respond_info(
#             "stepper_a: position_endstop: %.6f angle: %.6f arm_length: %.6f\n"
#             "stepper_b: position_endstop: %.6f angle: %.6f arm_length: %.6f\n"
#             "stepper_c: position_endstop: %.6f angle: %.6f arm_length: %.6f\n"
#             "delta_radius: %.6f"
#             % (self.endstops[0], self.angles[0], self.arms[0],
#                self.endstops[1], self.angles[1], self.arms[1],
#                self.endstops[2], self.angles[2], self.arms[2],
#                self.radius))

def load_kinematics(toolhead, config):
    return HexapodKinematics(toolhead, config)

