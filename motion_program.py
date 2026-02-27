import numpy as np
import math

from machine import Machine
from controller import Controller, GoToController


class MotionProgramStatus:
    INACTIVE = 0
    RUNNING = 1
    PAUSING = 2
    RESUMING = 3
    PAUSED = 4
    FINISHED = 5

class MotionMode:
    ABSOLUTE = 0
    RELATIVE = 1

class MotionProgram:

    name : str
    controller : Controller
    machine : Machine

    in_state = {}
    out_state = {}

    status = MotionProgramStatus.INACTIVE

    # def __init__(self, name:str, controller:Controller):
    #     self.name = name
    #     self.controller = controller

    def receive_input(self, input_data):
        pass

    def start(self, init_state = None):
        self.status = MotionProgramStatus.RUNNING
        if init_state is not None:
            self.in_state = init_state

    def run(self) -> np.ndarray:
        pass


class PrePlannedPath(MotionProgram):

    motion_mode : MotionMode
    path : np.ndarray

    paused_position : np.ndarray

    RAISED_PEN_DELTA = 10

    t : float

    def __init__(self, 
                machine : Machine, 
                velocity: float, 
                axes : list, 
                mode : MotionMode):
        self.controller = GoToController(machine, velocity, axes)
        self.machine = machine
        self.name = "pre planned path"
        self.motion_mode = mode
        self.path = np.empty((0, len(axes)))

    def start(self):
        super().start()

        self.t = 0

        # Relative mode: compute global positions based on machine position at start
        if self.motion_mode == MotionMode.RELATIVE:
            start_pos = self.machine.end_effector_pos[self.axes]
            self.path += start_pos
            # From now on we can consider the path positions as absolute coordinates

    def pause(self) -> np.ndarray:
        self.status = MotionProgramStatus.PAUSING

        self.paused_position = self.machine.end_effector_pos[self.axes]

        # TODO: this is probably where we may want to execute a "raise pen" command for plotting,
        # or a "retract" filament command for 3D printing => pause and resume are process specific

        # - queue raise pen command
        raised_position = np.array([self.paused_position[0], self.paused_position[1], self.paused_position[1] + self.RAISED_PEN_DELTA])
        self.controller.input(raised_position)

    def resume(self) -> np.ndarray:
        self.status = MotionProgramStatus.RESUMING

        # Queue the motion to go at paused position + z offset
        raised_position = np.array([self.paused_position[0], self.paused_position[1], self.paused_position[1] + self.RAISED_PEN_DELTA])
        self.controller.input(raised_position)

    def receive_input(self, input_data):
        if "path_pt" in input_data:
            self.add_pt(input_data["path_pt"])

    def add_point(self, pt):
        # can only add points before the program starts
        if self.status == MotionProgramStatus.RUNNING:
            print("PrePlannedPath program: can't add more points while running")
            return
        self.path = np.row_stack([self.path, pt])

    def run(self) -> np.ndarray:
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
            elif self.status == MotionProgramStatus.RESUMING:
                self.controller.input(self.paused_position) # This one seems potentially process specific too?
                self.paused_position = None
                self.status = MotionProgramStatus.RUNNING
                # TODO: check that we resume on correct pt idx

        motion_cmd = self.controller.run()
        return motion_cmd