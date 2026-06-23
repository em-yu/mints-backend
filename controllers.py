import numpy as np
import math
from enum import Enum

from machine import Machine
# from controller import Controller, GoToController, MoveController

LOOP_PERIOD_S = 0.001
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
#  this one must match the value in Stepdance library generators.cpp
MAX_STEPS_PER_PERIOD = 5 # max of 25k steps / seconds => max of 25 steps per ms (loop period)

# MAX_CHANNEL_ACCELERATION_PER_S = 100 # steps / seconds^2

def normalize_vec(vec, precision=1e-6):
    norm = np.linalg.norm(vec)
    if norm > precision:
        return vec / norm
    return vec

def clamp_vec_norm(vec, max_norm):
    vec_norm = np.linalg.norm(vec)
    if vec_norm > max_norm:
        return max_norm * vec / vec_norm
    else:
        return vec
    

def encode_for_serial(int_delta : np.ndarray):

    bytes_delta = b''

    for d in int_delta:
        bytes_delta += int(d).to_bytes(1, byteorder='big', signed=True)

    return bytes_delta

class ControllerStatus(Enum):
    INACTIVE = 0
    RUNNING = 1
    # PAUSING = 2
    # RESUMING = 3
    PAUSED = 2
    FINISHED = 3

class MotionMode(Enum):
    ABSOLUTE = 0
    RELATIVE = 1

class Controller:

    name : str
    # controller : Controller
    machine : Machine

    status = ControllerStatus.INACTIVE

    # latest_commanded_position : np.ndarray

    def __init__(self, name:str, machine:Machine):
        self.name = name
        # self.controller = controller
        self.machine = machine

    def receive_input(self, input_data):
        pass

    def start(self):
        self.status = ControllerStatus.RUNNING

    def pause(self):
        self.status = ControllerStatus.PAUSED


    def deactivate(self):
        self.status = ControllerStatus.INACTIVE

    def compute_next_frame(self) -> np.ndarray:
        return np.zeros(len(self.machine.channels))

    def run(self) -> bytes:
        if (self.status == ControllerStatus.PAUSED or self.status == ControllerStatus.INACTIVE or self.status == ControllerStatus.FINISHED):
            self.machine.move(np.zeros(len(self.machine.channels)))
            return encode_for_serial(np.zeros(len(self.machine.channels))) # send zero motion
        
        delta_world = self.compute_next_frame()

        # all_axes_dp[self.controller.axes] = dp # assign controlled axes

        # Inv kinematics => per stepper motion
        delta_machine = np.zeros(len(self.machine.channels))
        delta_machine[self.axes] = delta_world
        controlled_channels_delta_in_period = self.machine.inv(delta_machine) # in steps/loop
        # Map to the 4 output channels as specified by controller
        all_channels_delta_in_period = np.zeros(4)
        all_channels_delta_in_period[self.axes] = controlled_channels_delta_in_period[self.axes]

        # Limit deltas to stay within acceleration constraints
        # - compute acceleration by finite differences
        # accel_per_channel = (all_channels_delta_in_period - self.machine.channels_velocity)

        # channel_with_max_accel = np.argmax(np.abs(accel_per_channel))
        # clamped_accel = False
        # if (abs(accel_per_channel[channel_with_max_accel]) > MAX_STEPS_PER_PERIOD):
        #     print(f"Would violate acceleration constraint! acceleration = {accel_per_channel}")
        #     # sign = 1 if accel_per_channel[channel_with_max_accel] > 0 else -1
        #     print(self.machine.channels_velocity[channel_with_max_accel], all_channels_delta_in_period[channel_with_max_accel])
        #     alpha = (MAX_STEPS_PER_PERIOD) / abs(accel_per_channel[channel_with_max_accel])
        #     print(f"Rectifying velocities by a factor {alpha}")
        #     all_channels_delta_in_period = self.machine.channels_velocity + alpha * (all_channels_delta_in_period - self.machine.channels_velocity)
        #     print(all_channels_delta_in_period)
        #     clamped_accel = True
        # # else:
        # #     print("within accel constraint")


        # Encode values as [-128, 127] integers
        int_delta = np.clip(np.round(128 * all_channels_delta_in_period / MAX_STEPS_PER_PERIOD), -128, 127).astype(int)
        # print(int_delta)

        # if clamped_accel:
        #     print(int_delta)

        # Send to stepdance through serial
        # if stepdance_writer is not None:
        # bytes_delta = int(int_delta[0]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[1]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[2]).to_bytes(1, byteorder='big', signed=True)
            # await stepdance_send(stepdance_writer, bytes_delta)

        # Apply to virtual machine and update UI
        rounded_delta = int_delta / 128 * MAX_STEPS_PER_PERIOD
        self.machine.move(rounded_delta)
        
        # Always store the latest machine state enforced by this motion program
        # self.latest_commanded_position = self.machine.end_effector_pos.copy()

        return encode_for_serial(int_delta)
    
    # def serialize(self):
    #     pass

class GoToTarget(Controller):

    # motion_mode : MotionMode
    target : np.ndarray
    velocity : float
    axes = [0, 1, 2]

    # t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float):
                # axes : list):

        self.target = None
        self.velocity = velocity
        # self.t = 0

        super().__init__("go to target", machine)


    def receive_input(self, input_data):
        # print("receive")
        if "target" in input_data:
            self.target = np.array(input_data["target"])

    def compute_next_frame(self):
        if self.target is None:
            return np.zeros(len(self.machine.end_effector_pos))
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos

        vec_to_target = self.target - curr_pos
        dist_to_target = np.linalg.norm(vec_to_target)
        # self.t = 1 - dist_to_target / self.motion_length if self.motion_length > self.machine.machine_precision else 1
        if dist_to_target < self.machine.machine_precision:
            self.target = None
            self.status = ControllerStatus.FINISHED
            # self.t = 1 # done
            # self.motion_length = None
            return np.zeros(len(self.machine.end_effector_pos))
        else:
            dir_to_target = normalize_vec(vec_to_target)
            next_vel = clamp_vec_norm(self.velocity * dir_to_target, dist_to_target)
            return next_vel
        

class GoToTargetAndExtrude(Controller):

    target : np.ndarray
    velocity : float
    axes = [0, 1, 2, 3]

    # t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float,
                ):
                # axes : list):

        self.target = None
        # self.target_E = None
        # self.extrusion_factor = 0
        self.velocity = velocity
        # When we send a command where the end-effector does not move but the extrusion is non-zero
        # then we move the extruder at this specified max velocity
        # self.max_extrusion_velocity = max_extrusion_velocity
        # self.t = 0

        super().__init__("go to target + extrude", machine)


    def receive_input(self, input_data):
        # print("receive")
        if "target" in input_data:
            target = np.array(input_data["target"])
            if len(target) == 3:
                target = np.append(target, self.machine.extruder_pos)

            self.target = target


    def compute_next_frame(self):
        if self.target is None:
            return np.zeros(len(self.machine.end_effector_pos) + 1)
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos
        curr_E = self.machine.extruder_pos

        # target_pos = self.target[[0, 1, 2]]
        # target_E = self.target[3]

        vec_to_target = self.target - np.append(curr_pos, curr_E)
        dist_to_target = np.linalg.norm(vec_to_target)
        # self.t = 1 - dist_to_target / self.motion_length if self.motion_length > self.machine.machine_precision else 1
        if dist_to_target < self.machine.machine_precision:
            self.target = None
            self.status = ControllerStatus.FINISHED
            # self.extrusion_factor = 0
            # self.motion_length = None
            return np.zeros(len(self.machine.end_effector_pos) + 1)
        else:
            # print(f"remaining xyz dist = {dist_to_target}, remaining e dist = {abs(self.target_E - curr_E)}")
            # if dist_to_target > self.machine.machine_precision:
            # dir_to_target = normalize_vec(vec_to_target)
            norm_3d = np.linalg.norm(vec_to_target[:3])
            if norm_3d > 1e-6:
                dir_to_target = vec_to_target / norm_3d
            else:
                dir_to_target = vec_to_target
            vel = self.velocity #if dir_to_target[3] < self.machine.machine_precision else self.velocity + self.extrusion_velocity
            next_vel = vel * dir_to_target
            # print("desired velocity:", next_vel)

            # make sure we're not blowing velocity limit of any axis
            vel_limits = np.abs(self.machine.fwd(np.repeat(MAX_STEPS_PER_PERIOD, repeats = len(next_vel))))
            # print("velocity limit:", vel_limits)
            clamping_multipliers_per_dim = np.zeros(len(next_vel))
            non_zero_axes = np.abs(next_vel) > self.machine.machine_precision
            clamping_multipliers_per_dim[non_zero_axes] = np.abs(next_vel[non_zero_axes]) / vel_limits[non_zero_axes]

            clamping_multiplier = np.max(clamping_multipliers_per_dim)

            if clamping_multiplier > 1:
                # print(f"clamped velocity by {clamping_multiplier} because of axis {np.argmax(clamping_multipliers_per_dim)}")
                # print(clamping_multipliers_per_dim)
            
                next_vel /= clamping_multiplier

            next_vel = clamp_vec_norm(next_vel, dist_to_target)

            # else:
            #     next_vel = np.zeros(len(self.machine.end_effector_pos))
            # # compute extrusion channel
            # if abs(self.target_E - curr_E) > self.machine.machine_precision:
            #     next_delta_E = self.extrusion_factor
            #     # prevent overshooting by clamping
            #     if (next_delta_E > 0 and curr_E + next_delta_E > self.target_E) or (next_delta_E < 0 and curr_E + next_delta_E < self.target_E):
            #         next_delta_E = self.target_E - curr_E
            #         # print("clamping")
            #     # print(next_delta_E)
            # else:
            #     next_delta_E = 0

            return next_vel
        



class Jog(Controller):

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list):

        self.velocity = velocity
        self.displacement = np.zeros(len(axes))
        self.axes = axes
        super().__init__("jog", machine)

    def receive_input(self, input_data):
        if "direction" in input_data and self.status == ControllerStatus.RUNNING:
            # self.controller.input(np.array(input_data["direction"]))
            self.displacement = self.velocity * normalize_vec(np.array(input_data["direction"]), self.machine.machine_precision)

    def pause(self) -> np.ndarray:
        self.status = ControllerStatus.PAUSED;

    def compute_next_frame(self):
        return self.displacement
