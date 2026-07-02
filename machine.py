import numpy as np
import math

class Machine:

    machine_precision : float
    axes_index : list

    end_effector_pos : np.ndarray
    channels : np.ndarray
    channels_velocity : np.ndarray

    per_axis_velocity_limits : np.ndarray

    # nb_axes : int

    # up_bounds : np.ndarray
    # low_bounds : np.ndarray

    # def get_end_effector_pos(self):
        # return self.end_effector_pos
    
    # def set_end_effector_position(self, pos : np.ndarray) -> bool:
        # Unimplemented in base class
        # return False

class CoreXYandZ(Machine):

    def __init__(
            self,
            ratio_A,
            ratio_B,
            ratio_Z,
            vel_limits
    ):
        self.axes_index = [0, 1, 2]

        self.machine_precision = math.sqrt(ratio_A * ratio_B)
        self.machine_precision_per_axis = np.abs(np.array([ratio_A, ratio_B, ratio_Z]))
        self.per_axis_velocity_limits = vel_limits
        
        self.transmission_ratio_A = ratio_A
        self.transmission_ratio_B = ratio_B
        self.transmission_ratio_Z = ratio_Z

        self.end_effector_pos = np.zeros(3, dtype=float)
        self.channels = np.zeros(3, dtype=float)

        self.channels_velocity = np.zeros(4, dtype=float)


        # self.up_bounds = np.array([max_X, max_Y, max_Z], dtype=float)
        # self.low_bounds = np.array([min_X, min_Y, min_Z], dtype=float)

        # self.nb_axes = 3

    def fwd(self, dC) -> np.ndarray:
        dA, dB, dZ = dC
        # transmission
        dA_world = dA * self.transmission_ratio_A
        dB_world = dB * self.transmission_ratio_B
        # kinematics
        dX = 0.5 * (dA_world + dB_world)
        dY = 0.5 * (dA_world - dB_world)
        dZ *= self.transmission_ratio_Z
        return np.array([dX, dY, dZ])
    
    def inv(self, dP) -> np.ndarray:
        dX, dY, dZ = dP
        # kinematics
        dA = dX + dY
        dB = dX - dY
        # transmission
        dA /= self.transmission_ratio_A
        dB /= self.transmission_ratio_B
        dZ /= self.transmission_ratio_Z
        return np.array([dA, dB, dZ])
    
    def move(self, delta_channels : np.ndarray):
        self.channels_velocity = delta_channels
        self.channels = self.channels + delta_channels
        self.end_effector_pos = self.fwd(self.channels)

    def get_position(self):
        return {
            'x': self.end_effector_pos[0],
            'y': self.end_effector_pos[1],
            'z': self.end_effector_pos[2]
        }
    
    def compute_max_linear_rates(self, channel_max_step_rate):
        # np.abs(self.fwd(channel_max_step_rate[self.axes_index]))
        return np.abs(channel_max_step_rate[self.axes_index] * np.array([self.transmission_ratio_A, self.transmission_ratio_B, self.transmission_ratio_Z]))



class XYZE(Machine):

    def __init__(
            self,
            ratio_X,
            ratio_Y,
            ratio_Z,
            ratio_E,
            vel_limits
            # min_X,
            # min_Y,
            # min_Z,
            # max_X,
            # max_Y,
            # max_Z
    ):
        self.axes_index = [0, 1, 2, 3]

        self.machine_precision = math.sqrt(ratio_X * ratio_Y)
        self.machine_precision_per_axis = np.abs(np.array([ratio_X, ratio_Y, ratio_Z, ratio_E]))
        self.per_axis_velocity_limits = vel_limits
        
        self.transmission_ratio_X = ratio_X
        self.transmission_ratio_Y = ratio_Y
        self.transmission_ratio_Z = ratio_Z
        self.transmission_ratio_E = ratio_E

        self.end_effector_pos = np.zeros(4, dtype=float)
        # self.extruder_pos = 0
        self.channels = np.zeros(4, dtype=float)

        self.channels_velocity = np.zeros(4, dtype=float)

        # self.up_bounds = np.array([max_X, max_Y, max_Z], dtype=float)
        # self.low_bounds = np.array([min_X, min_Y, min_Z], dtype=float)

        # self.nb_axes = 3

    def fwd(self, dC) -> np.ndarray:
        dX, dY, dZ, dE = dC
        # transmission
        # dA_world = dA * self.transmission_ratio_A
        # dB_world = dB * self.transmission_ratio_B
        # kinematics
        dX_world = dX * self.transmission_ratio_X
        dY_world = dY * self.transmission_ratio_Y
        dZ_world = dZ * self.transmission_ratio_Z
        dE_world = dE * self.transmission_ratio_E
        return np.array([dX_world, dY_world, dZ_world, dE_world])
    
    def inv(self, dP) -> np.ndarray:
        dX, dY, dZ, dE = dP
        # # kinematics
        # dA = dX + dY
        # dB = dX - dY
        # # transmission
        # dA /= self.transmission_ratio_A
        # dB /= self.transmission_ratio_B
        # dZ /= self.transmission_ratio_Z
        return np.array([
            dX / self.transmission_ratio_X,
            dY / self.transmission_ratio_Y,
            dZ / self.transmission_ratio_Z,
            dE / self.transmission_ratio_E,
            ])
    
    def move(self, delta_channels : np.ndarray):
        self.channels_velocity = delta_channels
        self.channels = self.channels + delta_channels
        xyze = self.fwd(self.channels)
        self.end_effector_pos = xyze
        # self.extruder_pos = xyze[3]

    def get_position(self):
        return {
            'x': self.end_effector_pos[0],
            'y': self.end_effector_pos[1],
            'z': self.end_effector_pos[2],
            'e': self.end_effector_pos[3],
        }
    
    def compute_max_linear_rates(self, channel_max_step_rate):
        return np.abs(channel_max_step_rate * np.array([self.transmission_ratio_X, self.transmission_ratio_Y, self.transmission_ratio_Z, self.transmission_ratio_E]))

