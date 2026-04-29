import numpy as np

from machine import Machine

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
    
class Controller:
    machine : Machine
    velocity : float # this one should be bound by machine velocity limits ultimately
    axes = []

    def run(self) -> np.ndarray:
        pass

    def input(self, data):
        pass


    def set_velocity(self, vel):
        self.velocity = vel



class MoveController(Controller):

    # Internal state
    displacement_direction: np.ndarray

    def __init__(self, machine, velocity, axes):
        self.machine = machine
        self.velocity = velocity
        self.displacement_direction = np.zeros(len(axes), float)
        self.axes = axes

    def input(self, direction_vector : np.ndarray):
        # Store previous direction vector (for smooth transition)
        self.displacement_direction = normalize_vec(direction_vector, self.machine.machine_precision) * self.velocity

    # Called every frame
    def run(self) -> np.ndarray:
        return self.displacement_direction
    

class SteeringController(Controller):

    # machine : Machine
    # output_velocity : np.ndarray

    # velocity : float # this one should be bound by machine velocity limits ultimately
    nb_transition_frames : int

    # Internal state
    input_target : np.ndarray
    prev_dir : np.ndarray = None
    # curr_dir : np.ndarray = None
    transition_frame_idx : int = -1

    def __init__(self, machine, velocity, nb_transition_frames, axes):
        self.machine = machine
        self.velocity = velocity
        self.nb_transition_frames = nb_transition_frames
        self.prev_dir = np.zeros(len(axes), float)
        self.axes = axes
        self.input_target = np.zeros(len(axes), float)

    def input(self, position : np.ndarray):
        # Start a transition? Only if we're still currently in motion
        if np.linalg.norm(self.input_target - self.machine.end_effector_pos[self.axes]) > self.machine.machine_precision:
            self.transition_frame_idx = 0

        # Store previous direction vector (for smooth transition)
        self.prev_dir = normalize_vec(self.input_target - self.machine.end_effector_pos[self.axes])
        self.input_target = position

    # Called every frame
    def run(self) -> np.ndarray:
        # Compute new position for the next frame
        curr_pos = self.machine.end_effector_pos[self.axes]
        curr_dir = normalize_vec(self.input_target - curr_pos)

        if self.transition_frame_idx < 0 or self.transition_frame_idx == self.nb_transition_frames:
            next_vel = self.velocity * curr_dir
            next_vel = clamp_vec_norm(next_vel, np.linalg.norm(self.input_target - curr_pos))
            self.transition_frame_idx = -1 # no transition
        else:
            # Currently in transition period
            u = self.transition_frame_idx / self.nb_transition_frames
            next_vel = self.velocity * (u * curr_dir + (1 - u) * self.prev_dir)
            self.transition_frame_idx += 1

        # self.machine.set_end_effector_position(next_pos)
        return next_vel

class QueuedTargetsController(Controller):

    # machine : Machine

    # velocity : float # this one should be bound by machine velocity limits ultimately

    position_queue : np.ndarray

    current_target : np.ndarray

    def __init__(self, machine, velocity, axes):
        self.machine = machine
        self.velocity = velocity
        self.axes = axes
        self.position_queue = np.empty((0, len(axes)), dtype=float)
        self.current_target = None

    def input(self, position_targets : np.ndarray):
        self.position_queue = np.row_stack([self.position_queue, position_targets])
        # print(self.position_queue)

    def dequeue_next(self):
        if len(self.position_queue > 0):
            self.current_target = self.position_queue[0]
            self.position_queue = self.position_queue[1:]
        else:
            self.current_target = None

    # Called every loop period
    def run(self) -> np.ndarray:
        if self.current_target is None:
            self.dequeue_next()
            return np.zeros(len(self.axes))
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos[self.axes]
        if np.linalg.norm(self.current_target - curr_pos) < self.machine.machine_precision:
            self.dequeue_next()
            return np.zeros(len(self.axes))
        else:
            dir_to_target = normalize_vec(self.current_target - curr_pos)
            next_vel = clamp_vec_norm(self.velocity * dir_to_target, np.linalg.norm(self.current_target - curr_pos))
            return next_vel

        # # Version where we work in terms of steps/loop
        # curr_pos = self.machine.end_effector_pos[self.axes]
        # dir_to_target = normalize_vec(self.current_target - curr_pos)
        # next_vel = clamp_vec_norm(self.velocity * dir_to_target, np.linalg.norm(self.current_target - curr_pos))
        

        # if np.linalg.norm(self.current_target - curr_pos) < self.machine.machine_precision:
        #     self.move_to_next_target()
        #     return np.zeros(len(self.axes))


class GoToController(Controller):

    # machine : Machine

    # velocity : float # this one should be bound by machine velocity limits ultimately

    target : np.ndarray

    t : float # parameter between 0 and 1 indicating where we're at in the motion
    motion_length : float

    # current_target : np.ndarray

    def __init__(self, machine, velocity, axes):
        self.machine = machine
        self.velocity = velocity
        self.axes = axes
        self.target = None
        self.t = 0

    def input(self, target_pos : np.ndarray):
        self.target = target_pos
        self.t = 0
        self.motion_length = np.linalg.norm(self.target - self.machine.end_effector_pos[self.axes])

    # Called every loop period
    def run(self) -> np.ndarray:
        if self.target is None:
            return np.zeros(len(self.axes))
        # Go towards current target
        # - did we reach it yet?
        curr_pos = self.machine.end_effector_pos[self.axes]

        # Update t
        vec_to_target = self.target - curr_pos
        dist_to_target = np.linalg.norm(vec_to_target)
        self.t = 1 - dist_to_target / self.motion_length if self.motion_length > self.machine.machine_precision else 1
        if dist_to_target < self.machine.machine_precision:
            self.target = None
            # self.t = 1 # done
            self.motion_length = None
            return np.zeros(len(self.axes))
        else:
            dir_to_target = normalize_vec(vec_to_target)
            next_vel = clamp_vec_norm(self.velocity * dir_to_target, dist_to_target)
            return next_vel