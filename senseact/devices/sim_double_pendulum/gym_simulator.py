# Copyright (c) 2018, The SenseAct Authors.
# All rights reserved.
#
# This source code is licensed under the BSD-style license found in the
# LICENSE file in the root directory of this source tree.
import time
import numpy as np
from senseact.sharedbuffer import SharedBuffer
from multiprocessing import Process

class GymSimulator():
    """A simulator that emulates real-world interactions.

    Runs a simulator (openai gym or mujoco) in a loop.1
    The simulator runs in parralel with the rl_agent,
    from which it reads the commanded action and sends
    its observations at the specified frequencies.
    """

    def __init__(self,
                 env,
                 gym_dt=0.001,
                 sensor_dt=[0.001, 0.001],
                 is_render=False,
                ):
        """Inits GymSimulator class with task and communication specific parameters.

        Args:
            env: mujoco or openaigym environment object.
            gym_dt: Time step length associated with gym environment cycle.
            sensor_dt: List of time steps assocaited with each sensor cycle.
            is_render: Flag that renders the simulation if set to True
        """
        self.initialize_buffer_variables()
        self.env = env
        self.gym_dt = gym_dt
        self.gym_update_time = time.time()
        self.sim_action_dim = len(self.env.action_space.low)
        self.observation_dim = len(self.env.observation_space.low)
        self.is_render = is_render

        #Starts process for each sensor (asynchronous updates to simulate real-world communications)
        robot_buffer_list = [self.sim_cart_obs_buffer, self.sim_rod_obs_buffer]
        index_list = [[0, 5], [1, 3, 6, 2, 4, 7]]
        self.sensor_pp = []
        for counter in range(len(robot_buffer_list)):
            self.sensor_pp.append(
                Process(target=self.sensor_loop,
                        args=(sensor_dt[counter],
                              robot_buffer_list[counter],
                              self.gym_obs_buffer,
                              index_list[counter])))
            self.sensor_pp[counter].start()
            counter += 1

    def update_from_gym(self, robot_buffer_list, gym_buffer, obs_index):
        """Reads most recent observations from gym buffer and updates the rl_buffer.

        Args:
            robot_buffer_list: buffer used to update the observations for a sensor
                at a given timestep sensor_dt.
            gym_buffer: buffer used to publish the observations at a given timestep
                gym_dt.
            obs_index: Observation index (or list of indices) associated with the
                particular sensor.
        """
        pass

    def sensor_loop(self, sensor_dt, robot_buffer_list, gym_buffer, obs_index):
        """Runs as separate process. Update rl_buffer for a given sensor at a desired frequency.

        Args:
            sensor_dt: timestep for this particular sensor
            robot_buffer_list: buffer used to update the observations for a sensor
                at a given timestep sensor_dt.
            gym_buffer: buffer used to publish the observations at a given timestep
                gym_dt.
            obs_index: Observation index (or list of indices) associated with the
                particular sensor.
        """
        pass

    def run_simulator(self):
        """Runs simulator in a loop calling the env.step() function."""
        pass

    def read_cart_sensor(self):
        """Gets sensor value from robot (blocking).

        Returns:
            List of observations associated with cart sensor.
        """
        pass

    def read_rod_sensor(self):
        """Gets sensor value from robot (blocking).

        Returns:
            List of observations associated with rod sensor.
        """
        pass

    def read_last_cart_sensor(self):
        """Get sensor value from robot (non-blocking)."""
        pass

    def read_last_rod_sensor(self):
        """Get sensor value from robot (non-blocking)."""
        pass

    def write_cart_action(self, action):
        """Sends commanded action to robot.

        Args:
            action: robot command to implement in env.step(action).
        """
        pass

    def initialize_buffer_variables(self):
        """Initializes buffer types used to pass data between python processes."""
        pass
