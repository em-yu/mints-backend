import numpy as np
import math
from enum import Enum

from machine import Machine
# from controller import Controller, GoToController, MoveController

LOOP_PERIOD_S = 0.001
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
#  this one must match the value in Stepdance library generators.cpp
MAX_STEPS_PER_PERIOD = 25 # max of 25k steps / seconds => max of 25 steps per ms (loop period)
# EY: I added a per-channel control of resolution to have the freedom to handle cases where
# some axes are expected to move really slow relative to others (eg extruder and Z of potterbot compared to X and Y)
# In the end I don't really need this for the potterbot example but the feature is still available
# These values have to match values in Stepdance generators.hpp (ie, we need to reupload Arduino sketch if changed)
MAX_STEPS_PER_PERIOD_PER_CHANNEL = np.array([5, 5, 5, 5])

# Number of channels that the stepdance board expects to receive at all frames
NUM_EXPECTED_CHANNELS = 4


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
    

def clamp_vec_for_machine_axes(machine, vec):
    # TODO: fix for 3 axes machines
    # throughput_vel_limits = np.abs(machine.fwd(MAX_STEPS_PER_PERIOD_PER_CHANNEL[machine.axes_index]))
    throughput_vel_limits = machine.compute_max_linear_rates(MAX_STEPS_PER_PERIOD_PER_CHANNEL)
    mechanical_vel_limits = machine.per_axis_velocity_limits
    vel_limits = np.minimum(throughput_vel_limits, mechanical_vel_limits)
    # print("velocity limit:", vel_limits)
    # print("mech limit:", mechanical_vel_limits)
    # print("throughput limit:", throughput_vel_limits)
    clamping_multipliers_per_dim = np.zeros(len(vec))
    non_zero_axes = np.abs(vec) > machine.machine_precision_per_axis
    clamping_multipliers_per_dim[non_zero_axes] = np.abs(vec[non_zero_axes]) / vel_limits[non_zero_axes]

    clamping_multiplier = np.max(clamping_multipliers_per_dim)

    if clamping_multiplier > 1:
        print(f"WARNING: clamped velocity by {clamping_multiplier} because of axis {np.argmax(clamping_multipliers_per_dim)}")
        # print(vec / clamping_multiplier)
        return vec / clamping_multiplier
    
    else:
        return vec

def encode_for_serial(int_delta : np.ndarray, flag : int = 1):

    bytes_delta = b''

    bytes_delta += flag.to_bytes(1, byteorder='big', signed=True)

    # for d in int_delta:
    for c in range(NUM_EXPECTED_CHANNELS):
        if c < len(int_delta):
            d = int(int_delta[c])
        else:
            d = 0
        bytes_delta += d.to_bytes(1, byteorder='big', signed=True)

    return bytes_delta

class ControllerStatus(Enum):
    INACTIVE = 0
    RUNNING = 1
    PAUSED = 2
    FINISHED = 3

class MotionMode(Enum):
    ABSOLUTE = 0
    RELATIVE = 1

class Controller:

    name : str
    machine : Machine

    status = ControllerStatus.INACTIVE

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
        return np.zeros(len(self.machine.end_effector_pos))

    def run(self) -> bytes:
        if (self.status == ControllerStatus.PAUSED or self.status == ControllerStatus.INACTIVE or self.status == ControllerStatus.FINISHED):
            self.machine.move(np.zeros(len(self.machine.channels)))
            return encode_for_serial(np.zeros(len(self.machine.channels))) # send zero motion
        
        delta_world = self.compute_next_frame()

        # Inv kinematics => per stepper motion
        delta_machine = np.zeros(len(self.machine.channels))
        delta_machine[self.machine.axes_index] = delta_world
        controlled_channels_delta_in_period = self.machine.inv(delta_machine) # in steps/loop
        # Map to the 4 output channels as specified by controller
        all_channels_delta_in_period = np.zeros(NUM_EXPECTED_CHANNELS)
        all_channels_delta_in_period[self.machine.axes_index] = controlled_channels_delta_in_period[self.machine.axes_index]

        # Encode values as [-128, 127] integers
        # print(all_channels_delta_in_period)
        int_delta = np.clip(np.round(128 * all_channels_delta_in_period / MAX_STEPS_PER_PERIOD_PER_CHANNEL), -128, 127).astype(int)
        # if np.any(int_delta != 0):
        #     print(int_delta)

        # Apply to virtual machine and update UI
        rounded_delta = int_delta / 128 * MAX_STEPS_PER_PERIOD_PER_CHANNEL
        self.machine.move(rounded_delta[self.machine.axes_index])

        return encode_for_serial(int_delta)
    

class GoToTarget(Controller):

    target : np.ndarray
    velocity : float
    axes = [0, 1, 2, 3]

    # t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float,
                # axes: list = None
                ):
                # axes : list):

        self.target = None
        self.velocity = velocity

        # if axes is not None:
        #     self.axes = axes

        super().__init__("go to target + extrude", machine)


    def receive_input(self, input_data):
        # print("receive")
        if "target" in input_data:
            target = np.array(input_data["target"])
            # default: keep extrusion pos the same
            if len(self.machine.axes_index) == 4 and len(target) == 3:
                target = np.append(target, self.machine.end_effector_pos[3])

            self.target = target


    def compute_next_frame(self):
        if self.target is None:
            return np.zeros(len(self.machine.end_effector_pos))
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos
        # curr_E = self.machine.extruder_pos

        # target_pos = self.target[[0, 1, 2]]
        # target_E = self.target[3]

        vec_to_target = self.target - curr_pos

        if np.all(np.abs(vec_to_target) < self.machine.machine_precision_per_axis):
            self.target = None
            self.status = ControllerStatus.FINISHED
            return np.zeros(len(self.machine.end_effector_pos))
        else:
            # WARNING: because we normalize velocity across all axes, the velocity specified as a target has weird weird units (XYZE norm)
            norm_4d = np.linalg.norm(vec_to_target)
            if norm_4d > 1e-6:
                dir_to_target = vec_to_target / norm_4d
            else:
                dir_to_target = vec_to_target
            next_vel = self.velocity * dir_to_target

            # make sure we're not blowing velocity limit of any axis
            next_vel = clamp_vec_for_machine_axes(self.machine, next_vel)

            # Clamp each axis to be exact if needed
            for axis in range(len(self.machine.axes_index)):
                if next_vel[axis] > 0 and self.machine.end_effector_pos[axis] + next_vel[axis] > self.target[axis]:
                    next_vel[axis] = vec_to_target[axis]
                elif next_vel[axis] < 0 and self.machine.end_effector_pos[axis] + next_vel[axis] < self.target[axis]:
                    next_vel[axis] = vec_to_target[axis]

            return next_vel
        
        

class GoToTargetVelocityExtrude(Controller):

    target : np.ndarray
    velocity : float
    axes = [0, 1, 2, 3]

    # t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float,
                # axes: list = None
                ):
                # axes : list):

        self.target = None
        self.velocity = velocity

        # if axes is not None:
        #     self.axes = axes

        super().__init__("go to target + extrude at given velocity", machine)


    def receive_input(self, input_data):
        print("receive")
        print(input_data)
        if "target" in input_data:
            # target : [x, y, z, ve]
            target = np.array(input_data["target"])
            # default: keep extrusion pos the same
            if len(self.machine.axes_index) == 4 and len(target) == 3:
                target = np.append(target, 0)

            self.target = target


    def compute_next_frame(self):
        if self.target is None:
            return np.zeros(len(self.machine.end_effector_pos))
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos
        # curr_E = self.machine.extruder_pos

        # target_pos = self.target[[0, 1, 2]]
        # target_E = self.target[3]

        target_xyz = self.target[:3]
        target_ve = self.target[3]

        vec_to_target_xyz = target_xyz - curr_pos[:3]
        # print(f"target_xyz = {target_xyz}, target_ve = {target_ve}, vec_to_target_xyz = {vec_to_target_xyz}")

        if np.all(np.abs(vec_to_target_xyz) < self.machine.machine_precision_per_axis[:3]):
            self.target = None
            self.status = ControllerStatus.FINISHED
            return np.zeros(len(self.machine.end_effector_pos))
        else:
            norm_3d = np.linalg.norm(vec_to_target_xyz)
            if norm_3d > 1e-6:
                dir_to_target = vec_to_target_xyz / norm_3d
            else:
                dir_to_target = vec_to_target_xyz
            # here it should be just for xyz (a 3D vector)
            next_vel_xyz = self.velocity * dir_to_target
            next_vel = np.append(next_vel_xyz, target_ve)

            # make sure we're not blowing velocity limit of any axis
            next_vel = clamp_vec_for_machine_axes(self.machine, next_vel)

            # Clamp each axis to be exact if needed
            for axis in range(len(vec_to_target_xyz)):
                if next_vel[axis] > 0 and self.machine.end_effector_pos[axis] + next_vel[axis] > self.target[axis]:
                    next_vel[axis] = vec_to_target_xyz[axis]
                elif next_vel[axis] < 0 and self.machine.end_effector_pos[axis] + next_vel[axis] < self.target[axis]:
                    next_vel[axis] = vec_to_target_xyz[axis]

            return next_vel
        


class Jog(Controller):

    def __init__(self, 
                machine : Machine, 
                velocity: float):
                # axes : list):

        self.velocity = velocity
        self.displacement = np.zeros(len(machine.axes_index))
        # self.axes = axes
        super().__init__("jog", machine)

    def receive_input(self, input_data):
        if "direction" in input_data and self.status == ControllerStatus.RUNNING:
            # self.controller.input(np.array(input_data["direction"]))
            target_displacement = self.velocity * normalize_vec(np.array(input_data["direction"]), self.machine.machine_precision)

            # make sure we're not blowing velocity limit of any axis
            self.displacement = clamp_vec_for_machine_axes(self.machine, target_displacement)

    def pause(self) -> np.ndarray:
        self.status = ControllerStatus.PAUSED;

    def compute_next_frame(self):
        return self.displacement
