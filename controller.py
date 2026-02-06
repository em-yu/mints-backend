import numpy as np

from machine import Machine

def normalize_vec(vec):
    norm = np.linalg.norm(vec)
    if norm > 0:
        return vec / norm
    return vec

def clamp_vec_norm(vec, max_norm):
    vec_norm = np.linalg.norm(vec)
    if vec_norm > max_norm:
        return max_norm * vec / vec_norm
    else:
        return vec

class SteeringController:

    machine : Machine
    # output_velocity : np.ndarray

    velocity : float # this one should be bound by machine velocity limits ultimately
    nb_transition_frames : int

    # Internal state
    input_target : np.ndarray
    prev_dir : np.ndarray = None
    # curr_dir : np.ndarray = None
    transition_frame_idx : int = -1
    axes = []

    def __init__(self, machine, velocity, nb_transition_frames, axes):
        self.machine = machine
        self.velocity = velocity
        self.nb_transition_frames = nb_transition_frames
        self.prev_dir = np.zeros(len(axes), float)
        self.axes = axes
        self.input_target = np.zeros(len(axes), float)

    def set_target(self, position : np.ndarray):
        # Store previous direction vector (for smooth transition)
        self.prev_dir = normalize_vec(self.input_target - self.machine.end_effector_pos[self.axes])
        self.input_target = position

        # direction = position - self.machine.end_effector_pos[self.axes]
        # dir_norm = np.linalg.norm(direction)
        # if dir_norm > 0:
        #     direction = direction / dir_norm
        # self.curr_dir = direction

        self.transition_frame_idx = 0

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
