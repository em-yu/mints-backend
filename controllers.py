import numpy as np
import math
from enum import Enum

from machine import Machine
# from controller import Controller, GoToController, MoveController

LOOP_PERIOD_S = 0.001
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
MAX_STEPS_PER_PERIOD = 25 # max of 25k steps / seconds => max of 25 steps per ms (loop period)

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
        # Encode values as [-128, 127] integers
        int_delta = np.clip(np.round(128 * all_channels_delta_in_period / MAX_STEPS_PER_PERIOD), -128, 127).astype(int)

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

    # def start(self):
    #     if self.target is not None:
    #         self.controller.input(self.target)
    #     # print(start_pt)
    #     super().start()
        

    # def pause(self) -> np.ndarray:

    #     super().pause()

        # Clear input path
        # self.target = None
        # print("pausing")
        # print(self.t)
        # print(self.machine.end_effector_pos)

        # Return the current t so that we can resume at it?
        # or just preserve it

    # def resume(self) -> np.ndarray:

    #     super().resume()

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
        
        # return super().compute_next_frame()

    # def run(self) -> bytes:
    #     # Set new target for controller if we are still working through the path
    #     if self.target is None:
    #         # if self.status == MotionProgramStatus.RUNNING:
    #         self.status = MotionProgramStatus.FINISHED
    #     # else:
    #         # update t
    #         # u = self.controller.t
    #         # self.t = math.floor(self.t) + u # todo: if t below 0 (before first point) clip to 0

    #     return super().run()
    
    # def serialize(self):
    #     return {
    #         "target": self.target.tolist(),
    #         "t": self.controller.t
    #     }

class GoToTargetAndExtrude(Controller):

    # motion_mode : MotionMode
    target_pos : np.ndarray
    extrusion_factor : float
    velocity : float
    axes = [0, 1, 2, 3]

    # t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float,
                max_extrusion_velocity: float
                ):
                # axes : list):

        self.target_pos = None
        self.target_E = None
        self.extrusion_factor = 0
        self.velocity = velocity
        # When we send a command where the end-effector does not move but the extrusion is non-zero
        # then we move the extruder at this specified max velocity
        self.max_extrusion_velocity = max_extrusion_velocity
        # self.t = 0

        super().__init__("go to target + extrude", machine)

    # def start(self):
    #     if self.target is not None:
    #         self.controller.input(self.target)
    #     # print(start_pt)
    #     super().start()
        

    # def pause(self) -> np.ndarray:

    #     super().pause()

        # Clear input path
        # self.target = None
        # print("pausing")
        # print(self.t)
        # print(self.machine.end_effector_pos)

        # Return the current t so that we can resume at it?
        # or just preserve it

    # def resume(self) -> np.ndarray:

    #     super().resume()

    def receive_input(self, input_data):
        # print("receive")
        if "target" in input_data:
            target = np.array(input_data["target"])
            if len(target) == 4:
                # Compute the extrusion factor
                self.target_pos = target[[0, 1, 2]]
                self.target_E = target[3]
            elif len(target) == 3:
                self.target_pos = target
                self.target_E = self.machine.extruder_pos
            # print(self.target_E)
            E_delta = self.target_E - self.machine.extruder_pos
            curr_pos = self.machine.end_effector_pos
            initial_distance = np.linalg.norm(self.target_pos - curr_pos)
            if initial_distance > self.machine.machine_precision:
                self.extrusion_factor = E_delta * self.velocity / initial_distance
                # print(E_delta, self.extrusion_factor)
                # Clamp: warning, this could cause 
                if self.extrusion_factor > self.max_extrusion_velocity:
                    print("WARNING: requested extrusion for this move is larger than max extrusion velocity, clamping.")
                    self.extrusion_factor = self.max_extrusion_velocity
            else:
                if E_delta > 0:
                    self.extrusion_factor = self.max_extrusion_velocity
                elif E_delta < 0:
                    self.extrusion_factor = -self.max_extrusion_velocity


    def compute_next_frame(self):
        if self.target_pos is None and self.extrusion_factor == 0:
            return np.zeros(len(self.machine.end_effector_pos) + 1)
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos
        curr_E = self.machine.extruder_pos

        # target_pos = self.target[[0, 1, 2]]
        # target_E = self.target[3]

        vec_to_target = self.target_pos - curr_pos
        dist_to_target = np.linalg.norm(vec_to_target)
        # self.t = 1 - dist_to_target / self.motion_length if self.motion_length > self.machine.machine_precision else 1
        if dist_to_target < self.machine.machine_precision and abs(self.target_E - curr_E) < self.machine.machine_precision:
            self.target = None
            self.status = ControllerStatus.FINISHED
            self.extrusion_factor = 0
            # self.motion_length = None
            return np.zeros(len(self.machine.end_effector_pos) + 1)
        else:
            # print(f"remaining xyz dist = {dist_to_target}, remaining e dist = {abs(self.target_E - curr_E)}")
            if dist_to_target > self.machine.machine_precision:
                dir_to_target = normalize_vec(vec_to_target)
                next_vel = clamp_vec_norm(self.velocity * dir_to_target, dist_to_target)
            else:
                next_vel = np.zeros(len(self.machine.end_effector_pos))
            # compute extrusion channel
            if abs(self.target_E - curr_E) > self.machine.machine_precision:
                next_delta_E = self.extrusion_factor
                # prevent overshooting by clamping
                if (next_delta_E > 0 and curr_E + next_delta_E > self.target_E) or (next_delta_E < 0 and curr_E + next_delta_E < self.target_E):
                    next_delta_E = self.target_E - curr_E
                    # print("clamping")
                # print(next_delta_E)
            else:
                next_delta_E = 0

            return np.append(next_vel, next_delta_E)
        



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

    # def resume(self) -> np.ndarray:
    #     self.status = MotionProgramStatus.RUNNING;
    
    # def serialize(self):
    #     return {
    #         "direction": self.controller.displacement_direction.tolist()
    #     }
