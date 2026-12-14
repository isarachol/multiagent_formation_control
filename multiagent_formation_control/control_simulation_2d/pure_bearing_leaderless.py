"""
Simulate Formation Control for N robots in 2D Environment
Assume pure bearing, leaderless, homogeneous agents
"""

import matplotlib.pyplot as plt
import numpy as np
from numpy import sin, cos, tan, arctan2, pi, deg2rad
from enum import Enum, auto


# CONSTANTS
# kinematics
LIN_SPEED = 1
ANG_SPEED = 1

# CONTROLLER WEIGHT
ALPHA_B = 1

# SIM PARAMS
STEP_SIZE = 0.3
SIM_TIME = 0.05
MAX_ITER = 2000
THRES = 0.001

DIM = 2
NUM_BOTS = 3
BOT_NAMES = np.empty(NUM_BOTS, dtype=object)
for i in range(NUM_BOTS):
    BOT_NAMES[i] = f"robot_{i}"

ROBOT_FOV = 2 * pi
X_MAX, X_MIN = 10.0, -10.0
Y_MAX, Y_MIN = 10.0, -10.0

class Controller(Enum):
    BEARING_LEADERLESS = auto()
    BEARING_LEADERBASED = auto()

class BearingControl:
    """
    Perform Prof. Tron's bearing formation control
    """

    def __init__(self, dim, target_num, alpha_b=ALPHA_B):
        self.dim = dim
        self.target_num = target_num
        self.alpha_b = alpha_b

    def get_gradient(self, b, bg):
        """
        gradient of phi b term in paper
        """

        return bg - b

    def get_control(self, b_all, bg_all):
        """
        input: set of neighbors, and set of goals
        output: cmd_vel
        """
        grad_all = np.zeros((self.target_num, self.dim))

        for neighbor in range(self.target_num): # could simplify, but in case gradient changes
            b_ij = b_all[[neighbor], :]
            bg_ij = bg_all[[neighbor], :]

            grad_all[[neighbor], :] = - self.alpha_b * self.get_gradient(b_ij, bg_ij)

        if self.target_num > 1:
            u = np.sum(grad_all, axis=0) # Bug fixed from me570
        else:
            u = grad_all[0, :]
        return u


class Robot:
    """
    For agent visualization
    x is [[x],[y]]
    yaw is theta (scalar) measured from horizon
    assume 2d
    """

    def __init__(
        self, id, x_init, yaw, fov, bg_all, color, controller=Controller.BEARING_LEADERLESS, converge_thres=THRES, plotter=plt
    ):
        self.id = id
        self.x = x_init
        self.yaw = yaw # not care right now
        self.fov = fov # not care right now
        self.bg_all = bg_all
        self.target_num = bg_all.shape[0]
        self.dim = DIM
        self.color = color
        self.converge_thres = converge_thres
        self.plotter = plotter

        match controller:
            case Controller.BEARING_LEADERLESS:
                self.controller = BearingControl(DIM, self.target_num)
            case Controller.BEARING_LEADERBASED:
                # TODO
                raise ValueError(f"Undefined controller {controller}")
            case _:
                raise ValueError(f"Undefined controller {controller}")
        
        self.b_all = np.zeros((self.target_num, self.dim))
        self.x_prev = self.x

    def sense_bearing(self, b_all):
        self.b_all = b_all

    def turn(self, u):
        self.yaw = np.arctan2(u[1], u[0])

    def move(self, step_size):
        """
        cmd_vel = np.array([[vx],[vy]])
        """
        self.x_prev = self.x
        control = self.controller.get_control(self.b_all, self.bg_all)
        self.turn(control)
        self.x = self.x + step_size * control  

        return self.x

    def is_converged(self):
        if np.mean((self.b_all - self.bg_all) ** 2) < self.converge_thres: # MSE
            return True
        return False

    def show(self, marker=None, ms=6):
        if marker is None:
            marker = (3, 0, np.rad2deg(self.yaw - pi / 2))

        self.plotter.plot(
            self.x[0, 0],
            self.x[0, 1],
            marker=marker,
            ms=ms,
            color=self.color,
        )
        


class Simulation2D:
    """
    Simulation environment
    """

    def __init__(self, robot_num=NUM_BOTS, x_init=None, bg_all=None):
        """
        Declare robot's properties in multi homogeneous agent system
        """
        self.robot_num = robot_num

        # Initialize robots' locations
        if x_init is None:
            x_init = self.init_rand_robots()
        self.x = x_init
        self.x_all = x_init

        # Set up goals
        if bg_all is None:
            bg_all = self.rand_bearing_goals()
        self.bg_all = bg_all
        self.b_all = np.zeros(bg_all.shape)

        color = ['b', 'g', 'r', 'c', 'm', 'y', 'k', 'w']
        self.robots = []
        yaw = 0
        for i in range(self.robot_num):
            x = x_init[[i], :]
            self.robots.append(
                Robot(
                    i,
                    x,
                    yaw,
                    ROBOT_FOV,
                    bg_all[i, :, :],
                    color[i],
                    Controller.BEARING_LEADERLESS
                )
            )

        self.step_size = STEP_SIZE
        self.steps = 0
        self.succeed = False

    def init_rand_robots(self):

        return np.hstack((  np.random.rand(self.robot_num, 1) * (X_MAX - X_MIN) + X_MIN,
                            np.random.rand(self.robot_num, 1) * (Y_MAX - Y_MIN) + Y_MIN))  # randomize start locations

    def rand_bearing_goals(self):

        rng = np.random.default_rng()
        xg = rng.uniform(-5, 5, size=(self.robot_num, DIM)) # Bug fixed
        bearings = np.zeros((self.robot_num, self.robot_num - 1, DIM))

        for agent in range(self.robot_num):
            k = 0
            for neighbor in range(self.robot_num):
                if agent != neighbor:
                    vec = xg[neighbor] - xg[agent]
                    bearings[agent, [k], :] = vec / np.linalg.norm(vec)
                    k += 1

        return bearings

    def update_bearings(self):
        for agent in range(self.robot_num):
            for neighbor in range(self.robot_num):
                if agent != neighbor:
                    neighbor_mod = neighbor
                    if agent < neighbor:
                        neighbor_mod -= 1

                    vec = self.robots[neighbor].x - self.robots[agent].x
                    self.b_all[agent, [neighbor_mod], :] = (vec) / np.linalg.norm(vec) # 1 x 2

            self.robots[agent].sense_bearing(self.b_all[agent, :, :])

    def run(self, show_plot=False):
        if show_plot:
            self.init_plot()

        for r in range(MAX_ITER):
            self.update_bearings()
            for r in range(self.robot_num):
                if r == 0:
                    x_new = self.robots[r].move(self.step_size)
                else:
                    x_new = np.vstack([x_new, self.robots[r].move(self.step_size)])
            self.x = x_new
            self.x_all = np.dstack([self.x_all, x_new]) # Keep historian
                
            if show_plot:
                self.plot()
                plt.pause(SIM_TIME * self.step_size)

            self.steps += 1

            # Check if converged
            if all(robot.is_converged() for robot in self.robots):
                self.succeed = True
                print(f"Done in {self.steps} steps")
                break

        if show_plot:
            self.end_plot()
            

    def init_plot(self):
            plt.ion()
            _, ax = plt.subplots(figsize=(10, 10))
            ax.set_xlabel("X-axis", fontsize=12)
            ax.set_ylabel("Y-axis", fontsize=12)
            ax.margins(0.1) 
            ax.grid(True, linestyle="--", alpha=0.7)
            ax.axhline(0, color="black", linewidth=0.5)
            ax.axvline(0, color="black", linewidth=0.5)
            ax.set_aspect("equal")
    
    def plot(self):
        for r in range(self.robot_num):
            self.robots[r].show()

    def end_plot(self, ms=15):
        for r in range(self.robot_num):
            self.robots[r].show('*', ms)
        self.draw_shape()
        self.draw_bg()
        plt.ioff()
        plt.show()

    def draw_shape(self):
        for agent in range(self.robot_num):
            neighbor = agent + 1
            if agent == self.robot_num - 1:
                neighbor = 0
            plt.plot([self.x[agent, 0], self.x[neighbor, 0]], 
                     [self.x[agent, 1], self.x[neighbor, 1]], 
                     "#FFD343", "--", lw=1.5)

    def draw_bg(self):
        for agent in range(self.robot_num):
            for neighbor in range(self.robot_num - 1):
                plt.quiver(self.x[agent, 0], self.x[agent, 1],
                           self.bg_all[agent, neighbor, 0], self.bg_all[agent, neighbor, 1],
                           angles="xy", scale_units="xy", scale=1,
                           color="black")

def automated_test(iter):
    succeed_count = 0
    for i in range(iter):
        sim = Simulation2D()
        sim.run()
        if sim.succeed:
            succeed_count += 1 

    print(f"Succeed {succeed_count} / {iter}")


if __name__ == "__main__":
    verbose = True

    sim = Simulation2D()
    sim.run(True)

    # automated_test(1000)