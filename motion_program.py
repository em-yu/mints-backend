import numpy as np
import math
from enum import Enum

from machine import Machine
from controller import Controller, GoToController, MoveController

LOOP_PERIOD_S = 0.001
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
MAX_STEPS_PER_PERIOD = 25 # max of 25k steps / seconds => max of 25 steps per ms (loop period)

def encode_for_serial(int_delta : np.ndarray):

    bytes_delta = b''

    for d in int_delta:
        bytes_delta += int(d).to_bytes(1, byteorder='big', signed=True)

    return bytes_delta

class MotionProgramStatus(Enum):
    INACTIVE = 0
    RUNNING = 1
    PAUSING = 2
    RESUMING = 3
    PAUSED = 4
    FINISHED = 5

class MotionMode(Enum):
    ABSOLUTE = 0
    RELATIVE = 1

class MotionProgram:

    name : str
    controller : Controller
    machine : Machine

    in_state = {}
    out_state = {}

    status = MotionProgramStatus.INACTIVE

    latest_commanded_position : np.ndarray

    def __init__(self, name:str, controller:Controller, machine:Machine):
        self.name = name
        self.controller = controller
        self.machine = machine

    def receive_input(self, input_data):
        pass

    def start(self):
        self.status = MotionProgramStatus.RUNNING

    def pause(self):
        self.status = MotionProgramStatus.PAUSED
        # self.paused_position = self.machine.end_effector_pos[self.axes]

    def resume(self) -> np.ndarray:
        self.status = MotionProgramStatus.RESUMING

    def deactivate(self):
        self.status = MotionProgramStatus.INACTIVE

    def run(self) -> bytes:
        if (self.status == MotionProgramStatus.PAUSED or self.status == MotionProgramStatus.INACTIVE or self.status == MotionProgramStatus.FINISHED):
            return encode_for_serial(np.zeros(len(self.machine.channels))) # send zero motion
        
        dp = self.controller.run()

        all_axes_dp = np.zeros(self.machine.nb_axes)

        all_axes_dp[self.controller.axes] = dp # assign controlled axes

        # Inv kinematics => per stepper motion
        next_channels_delta_in_period = self.machine.inv(all_axes_dp) # in steps/loop
        # Encode values as [-128, 127] integers
        int_delta = np.clip(np.round(128 * next_channels_delta_in_period / MAX_STEPS_PER_PERIOD), -128, 127).astype(int)

        # Send to stepdance through serial
        # if stepdance_writer is not None:
        # bytes_delta = int(int_delta[0]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[1]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[2]).to_bytes(1, byteorder='big', signed=True)
            # await stepdance_send(stepdance_writer, bytes_delta)

        # Apply to virtual machine and update UI
        rounded_delta = int_delta / 128 * MAX_STEPS_PER_PERIOD
        self.machine.move(rounded_delta)
        
        # Always store the latest machine state enforced by this motion program
        self.latest_commanded_position = self.machine.end_effector_pos.copy()

        return encode_for_serial(int_delta)
    
    def serialize(self):
        pass

class GoToTarget(MotionProgram):

    # motion_mode : MotionMode
    target : np.ndarray

    t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list):

        self.target = None
        # self.t = 0

        super().__init__("go to target", GoToController(machine, velocity, axes), machine)

    def start(self):
        if self.target is not None:
            self.controller.input(self.target)
        # print(start_pt)
        super().start()
        

    def pause(self) -> np.ndarray:

        super().pause()

        # Clear input path
        # self.target = None
        # print("pausing")
        # print(self.t)
        # print(self.machine.end_effector_pos)

        # Return the current t so that we can resume at it?
        # or just preserve it

    def resume(self) -> np.ndarray:

        super().resume()

    def receive_input(self, input_data):
        # print("receive")
        if "target" in input_data:
            self.target = np.array(input_data["target"])


    def run(self) -> bytes:
        # Set new target for controller if we are still working through the path
        if self.controller.target is None:
            # if self.status == MotionProgramStatus.RUNNING:
            self.status = MotionProgramStatus.FINISHED
        # else:
            # update t
            # u = self.controller.t
            # self.t = math.floor(self.t) + u # todo: if t below 0 (before first point) clip to 0

        return super().run()
    
    def serialize(self):
        return {
            "target": self.target.tolist(),
            "t": self.controller.t
        }

class ExecutePath(MotionProgram):

    motion_mode : MotionMode
    path : np.ndarray

    RAISED_PEN_DELTA = 10

    # Convention:
    # t => i, integer part is the index in the list of the current target point
    #   => u, float part is the parameter along the segment between p[i-1] and p[i]
    t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list, 
                mode : MotionMode):

        self.motion_mode = mode
        self.path = np.empty((0, len(axes)))
        self.t = -1

        super().__init__("pre planned path", GoToController(machine, velocity, axes), machine)

    def start(self):
        # self.t = 0
        # print("starting")
        # print(self.path)
        # print(self.t)
        # self.controller.input(self.path[0])
        # Set the first target based on the t value

        if self.t > 0 and len(self.path) > 1:
            start_segment_A_idx = math.floor(self.t)
            start_segment_B_idx = start_segment_A_idx + 1
            start_u = self.t - math.floor(self.t)
            start_pt = self.path[start_segment_A_idx] * (1 - start_u) + self.path[start_segment_B_idx] * start_u

            # this is a bit annoying...
            self.t -= 1
        else:
            start_pt = self.path[0]
        self.controller.input(start_pt)
        # print(start_pt)
        super().start()
        

    def pause(self) -> np.ndarray:

        super().pause()

        # Clear input path
        self.path = np.empty((0, self.path.shape[1]))
        # print("pausing")
        # print(self.t)
        # print(self.machine.end_effector_pos)

        # Return the current t so that we can resume at it?
        # or just preserve it

    def resume(self) -> np.ndarray:

        super().resume()

    def receive_input(self, input_data):
        # print("receive")
        if "path" in input_data:
            self.path = np.array(input_data["path"])
            # self.t = 0
            print(self.path)
        if "t" in input_data:
            self.t = input_data["t"]
            print(f"receive t = {self.t}")
        else:
            self.t = -1


    def run(self) -> bytes:
        # Set new target for controller if we are still working through the path
        if self.controller.target is None:
            if self.status == MotionProgramStatus.RUNNING:
                next_pt_idx = math.ceil(self.t) + 1
                # print(f"curr_pt_idx = {next_pt_idx}")
                if next_pt_idx < len(self.path):
                    self.controller.input(self.path[next_pt_idx])
                    self.t = next_pt_idx - 1
                    # print(f"t = {self.t}")
                else:
                    self.status = MotionProgramStatus.FINISHED
        else:
            # update t
            u = self.controller.t
            self.t = math.floor(self.t) + u # todo: if t below 0 (before first point) clip to 0

        return super().run()
    
    def serialize(self):
        return {
            "path": self.path.tolist(),
            "t": self.t
        }

class PrePlannedPath(MotionProgram):

    motion_mode : MotionMode
    path : np.ndarray

    RAISED_PEN_DELTA = 10

    t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list, 
                mode : MotionMode):

        self.motion_mode = mode
        self.path = np.empty((0, len(axes)))

        super().__init__("pre planned path", GoToController(machine, velocity, axes), machine)

    def start(self):
        self.t = 0
        self.controller.input(self.path[0])

        # Relative mode: compute global positions based on machine position at start
        # if self.motion_mode == MotionMode.RELATIVE:
        #     start_pos = self.machine.end_effector_pos[self.axes]
        #     self.path += start_pos
        #     # From now on we can consider the path positions as absolute coordinates

        super().start()
        

    def pause(self) -> np.ndarray:
        # TODO: this is probably where we may want to execute a "raise pen" command for plotting,
        # or a "retract" filament command for 3D printing => pause and resume are process specific
        # => is there a way to define it just through a "retraction" vector? Like [0, 0, d] for plotter, [0, 0, d, -e] for cartesian printer

        # - queue raise pen command
        raised_position = np.array([self.latest_commanded_position[0], self.latest_commanded_position[1], self.latest_commanded_position[2] + self.RAISED_PEN_DELTA])
        self.controller.input(raised_position)

        super().pause()

    def resume(self) -> np.ndarray:
        # Queue the motion to go back to paused position + z offset
        # raised_position = np.array([self.latest_commanded_position[0], self.latest_commanded_position[1], self.latest_commanded_position[1] + self.RAISED_PEN_DELTA])
        self.controller.input(self.latest_commanded_position)
        print("resuming, go to:")
        print(self.latest_commanded_position)

        super().resume()

    def receive_input(self, input_data):
        if "path_pt" in input_data:
            self.add_point(np.array(input_data["path_pt"]))

    def add_point(self, pt):
        # can only add points before the program starts
        if self.status == MotionProgramStatus.RUNNING:
            print("PrePlannedPath program: can't add more points while running")
            return
        self.path = np.row_stack([self.path, pt])

    def run(self) -> bytes:
        # Set new target for controller if we are still working through the path
        if self.controller.target is None:
            if self.status == MotionProgramStatus.RUNNING:
                curr_pt_idx = math.floor(self.t)
                if curr_pt_idx < len(self.path) - 1:
                    self.controller.input(self.path[curr_pt_idx + 1])
                    self.t = curr_pt_idx + 1
                else:
                    self.status = MotionProgramStatus.FINISHED
            elif self.status == MotionProgramStatus.PAUSING:
                self.status = MotionProgramStatus.PAUSED
                print("paused at")
                print(self.latest_commanded_position)
            elif self.status == MotionProgramStatus.RESUMING:
                pos_before_pausing = self.latest_commanded_position.copy()
                pos_before_pausing[2] -= self.RAISED_PEN_DELTA
                print("then go to")
                print(pos_before_pausing)
                self.controller.input(pos_before_pausing) # This one seems potentially process specific too?
                # print(self.controller.target)
                self.status = MotionProgramStatus.RUNNING
                self.t -= 1
                # TODO: check that we resume on correct pt idx

        return super().run()
    
    def serialize(self):
        return {
            "path": self.path.tolist()
        }
    


class Jog(MotionProgram):

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list):

        super().__init__("jog", MoveController(machine, velocity, axes=axes), machine)

    def receive_input(self, input_data):
        if "direction" in input_data and self.status == MotionProgramStatus.RUNNING:
            self.controller.input(np.array(input_data["direction"]))

    def pause(self) -> np.ndarray:
        self.status = MotionProgramStatus.PAUSED;

    def resume(self) -> np.ndarray:
        self.status = MotionProgramStatus.RUNNING;
    
    def serialize(self):
        return {
            "direction": self.controller.displacement_direction.tolist()
        }

class JogAndSave(MotionProgram):

    out_points : np.ndarray

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list):
        
        self.out_points = np.empty((0, len(axes)))

        super().__init__("jog_and_save", MoveController(machine, velocity, axes=axes), machine)

    def receive_input(self, input_data):
        if "direction" in input_data:
            self.controller.input(np.array(input_data["direction"]))
        if "event" in input_data and input_data["event"] == "SAVE":
            self.save_point()

    def save_point(self):
        self.out_points = np.row_stack([self.out_points, self.machine.end_effector_pos[self.controller.axes]])

    def pause(self) -> np.ndarray:
        self.status = MotionProgramStatus.PAUSED;

    def resume(self) -> np.ndarray:
        self.status = MotionProgramStatus.RUNNING;
    
    def serialize(self):
        return {
            "direction": self.controller.displacement_direction.tolist(),
            "out_points": self.out_points.tolist()
        }