"""
Figure generator for paper figures
"""

import matplotlib.pyplot as plt
import numpy as np
from numpy import sin, cos, tan, arctan2, pi, deg2rad


# HYPER PARAMETERS
# kinematics
TIME_STEP = 1
LIN_SPEED = 1
ANG_SPEED = 1

# control tuning parameters from paper
ALPHA_B = 1
ALPHA_D = 1

NUM_BOTS = 3  # Defines the number of robots in the formation
PID_P = 5
BOT_NAMES = np.empty(NUM_BOTS, dtype=object)
for i in range(NUM_BOTS):
    BOT_NAMES[i] = f"Robot {i}"

ROBOT_FOV = 2 * pi  # Parameter for the camera FOV

TIME_STEP_1 = 0.1  # For simulation purposes
LIN_SPEED_1 = 0.75  # Linear speed of the robot
ANG_SPEED_1 = 0.1  # Angular speed of the robot


class BearingControl:
    """
    Perform Prof. Tron's bearing formation control
    """

    def __init__(self, dim, target_num):
        self.dim = dim
        self.target_num = target_num

    def get_gradient(self, b_ij, b_g_ij, d_ij, d_g_ij):
        """
        gradient of phi b term in paper
        """
        # bearing data available --> relative(?) formation
        c_ij = b_g_ij.T @ b_ij
        fb = 1 - c_ij
        theta_ij = arctan2(b_ij[1][0], b_ij[0][0])
        theta_g_ij = arctan2(b_g_ij[1][0], b_g_ij[0][0])
        fb_diff = sin(
            theta_g_ij - theta_ij
        )  # -b_g_ij[1][0] - b_g_ij[0][0] #sin(theta_g_ij - theta_ij) # because c_ij is the dot product, the diretion of theta is not accounted for?

        # After taking the gradient myself. It works! But it doesn't seem much like in the paper though
        gradient_b = (
            b_g_ij - b_ij
        )  # -fb*b_ij - fb_diff*(np.eye(self.dim) - b_ij @ b_ij.T) @ b_g_ij

        # given distance data is available --> rigid formation
        q_ij = d_ij * c_ij - d_g_ij
        gradient_d = -q_ij * b_g_ij  # assuming fd = 1/2 q^2 --> fd' = q

        if d_g_ij == 0:  # if no distance determined
            gradient_d = np.array([[0], [0]])

        return gradient_b, gradient_d

    def get_control(self, b_ij, b_g_ij, d_ij, d_g_ij, alpha_b, alpha_d):
        """
        input: set of neighbors, and set of goals (+ alphas but whatever)
        output: cmd_vel
        """
        u = np.zeros((self.dim, self.target_num))
        for j in range(self.target_num):
            b_j = b_ij[:, [j]]
            d_j = d_ij[j]
            b_g = b_g_ij[:, [j]]
            d_g = d_g_ij[j]

            g_b, g_d = self.get_gradient(b_j, b_g, d_j, d_g)
            u[:, [j]] = -alpha_b * g_b - alpha_d * g_d
        if self.target_num > 1:
            u_sum = np.sum(u, axis=0)
        else:
            u_sum = u[:, 0]
        return u_sum


class RobotCart:
    """
    In ros2 environment developed, we can get x and yaw from /tf topic
    x is [[x],[y]]
    yaw is theta (scalar) measured from horizon
    assume 2d
    """

    def __init__(
        self, id, x_init, yaw, fov, target_num, angle_goals, color, alpha_b, alpha_d
    ):
        self.id = id
        self.x = x_init
        self.yaw = yaw
        self.fov = fov
        self.dim = x_init.shape[0]
        self.color = color
        self.alpha_b = alpha_b
        self.alpha_d = alpha_d

        bearing_goals = self.get_bearings_from_angles(angle_goals)
        self.b_g = bearing_goals  # range in order of importance
        self.target_num = target_num

        self.neighbor_locations = np.nan * np.zeros((self.dim, self.target_num))

        self.step = 0
        self.angle_accum = 0
        # self.control = BearingControl(self.dim, self.target_num)

        # self.bot_plot = ax.plot([], [], color="blue", marker=(3, 0, 0), label=f"Robot {self.id}")[0]
        # self.bot_text = ax.text(0, 0, "", fontsize=10)

    def get_bearing_from_angle(self, angle):
        bearing = np.array([[cos(angle)], [sin(angle)]])
        return bearing

    def get_bearings_from_angles(self, angles):
        n = len(angles)
        bearings = np.zeros((self.dim, n))
        for i, angle in enumerate(angles):
            bearings[:, [i]] = self.get_bearing_from_angle(angle)
        return bearings

    def get_distance_bearing(self, xi, xj):
        """
        xi and xi are [[x],[y]]
        """
        distance = np.linalg.norm(xj - xi)
        bearing = 1 / distance * (xj - xi)
        return distance, bearing

    def get_angle_bearing(self, bearing):
        angle = arctan2(bearing[1, 0], bearing[0, 0])
        return angle

    def get_angle_x(self, xi, xj):
        _, bearing = self.get_distance_bearing(xi, xj)
        angle = self.get_angle_bearing(bearing)
        return angle

    def turn(self, angular_velocity, time):
        self.yaw = self.yaw + angular_velocity * time
        if self.yaw > pi:
            self.yaw = self.yaw - 2 * pi
        elif self.yaw < -pi:
            self.yaw = self.yaw + 2 * pi
        # self.angle_accum = self.angle_accum + ANG_SPEED*TIME_STEP

    def move(self, control, time):
        """
        cmd_vel = np.array([[vx],[vy]])
        """
        speed = np.linalg.norm(control)
        angle = arctan2(control[1], control[0])
        self.yaw = angle  # assume turn works, can do while loop, but pointless here
        self.x = self.x + (speed * time) * self.get_bearing_from_angle(
            self.yaw
        )  # move where it's facing

    def is_visible(self, reading):
        x_j = reading
        theta_ij = self.get_angle_x(self.x, x_j)  # range (-pi, pi)
        if abs(self.yaw - theta_ij) < self.fov / 2:
            return True
        return False

    def check_agent(self, readings):
        """
        reading will be x of all other robots for now
        """
        for i in range(self.target_num):
            reading = readings[:, [i]]
            if self.is_visible(reading):
                self.neighbor_locations[:, [i]] = reading
            elif (
                self.angle_accum >= 2 * pi - self.fov
            ):  # if not visible and already saw everything
                self.neighbor_locations[:, [i]] = np.nan * np.zeros((self.dim, 1))

    def spawn(self):
        plt.plot(
            self.x[0, 0],
            self.x[1, 0],
            marker=(3, 0, np.rad2deg(self.yaw - pi / 2)),
            color=self.color,
        )
        # plt.text(self.x[0,0], self.x[1,0] + 0.2, f"bot {self.id}")

    def get_control_inputs(self, target_num, neighbor_locations):
        """
        get the bearing goals, bearing current, as well as distances for the detected neighbors
        """
        b_ij = np.zeros((self.dim, target_num))
        b_g_ij = np.zeros((self.dim, target_num))
        d_ij = np.zeros((target_num,))
        d_g_ij = np.zeros(
            (target_num,)
        )  # have it zero for now --> will not account for the term phi_d in cost function
        for i in range(target_num):
            d_ij[i], b_ij[:, [i]] = self.get_distance_bearing(
                self.x, neighbor_locations[:, [i]]
            )
        for j in range(target_num):  # for each goal to be assigned
            closest = np.inf
            closest_id = np.nan
            for k in range(target_num):  # get id of bearing closest to the goal bearing
                dist_k_j = np.linalg.norm(self.b_g[:, [k]] - b_ij[:, [j]])
                if dist_k_j < closest:
                    closest = dist_k_j
                    closest_id = k
            b_g_ij[:, [j]] = self.b_g[:, [closest_id]]

        return b_ij, b_g_ij, d_ij, d_g_ij

    def run_step(self, robot_locations):
        self.check_agent(robot_locations)  # check first
        if (
            np.isnan(self.neighbor_locations).any()
            and self.angle_accum < 2 * pi - self.fov
        ):  # if not turned around
            self.turn(ANG_SPEED, TIME_STEP)
            self.angle_accum = self.angle_accum + ANG_SPEED * TIME_STEP
        else:  # turned around fully or neighbors are all found, start controlling
            self.angle_accum = 0  # reset it
            target_num = self.target_num
            neighbor_locations = self.neighbor_locations
            if np.isnan(self.neighbor_locations).any():  # if some agent are not visible
                target_num = sum(np.isnan(self.neighbor_locations)[0, :])
                neighbor_locations = np.zeros((self.dim, target_num))
                temp = 0
                for i, neigh_missing in enumerate(
                    np.isnan(self.neighbor_locations[0, :])
                ):
                    if not neigh_missing:
                        neighbor_locations[:, [temp]] = self.neighbor_locations[:, [i]]
                # self.neighbor_locations = neightbor_locations
            neighbor_locations = robot_locations
            controller = BearingControl(self.dim, target_num)
            b_ij, b_g_ij, d_ij, d_g_ij = self.get_control_inputs(
                target_num, neighbor_locations
            )
            control_u = controller.get_control(
                b_ij, b_g_ij, d_ij, d_g_ij, self.alpha_b, self.alpha_d
            )
            # print("b" + str(b_ij))
            # print("goal" + str(b_g_ij))
            self.move(control_u, TIME_STEP)
        self.step = self.step + 1


class TwoDimensionEnvi:
    """
    Simulation environment
    """

    def __init__(self, robot_num, x_init=None, config=None):
        """
        Declare robot's properties in multi homogeneous agent system
        """
        self.robot_num = robot_num
        self.dim = 2
        self.robots = []

        # Initialize robots' locations
        if x_init is None:
            x_init = (
                np.random.rand(2, robot_num) * 10 - np.random.rand(2, robot_num) * 10
            )  # randomize start locations
        self.x = x_init
        self.x_prev = self.x + 10

        # get neighbors from x --> could be a function but for future
        neighbors = np.zeros((robot_num, 2, robot_num))
        for bot_id in range(self.robot_num):
            for neigh_id in range(self.robot_num):
                if bot_id == neigh_id:
                    neighbors[bot_id, :, neigh_id] = np.array([None, None])
                else:
                    neighbors[bot_id, :, neigh_id] = self.x[:, neigh_id]
        self.neighbors = neighbors
        self.steps = 0

        yaw = 0
        fov = 2 * pi
        # Set up goal configurations
        if config is None:
            config = [pi / 3, 2 * pi / 3, 0]  # config 1
        req_angles = config
        angle_goals = np.array(
            [
                [req_angles[0], req_angles[1]],
                [req_angles[0] + pi, req_angles[2] + pi],
                [req_angles[1] + pi, req_angles[2]],
            ]
        )
        color = ["r", "g", "b"]
        for i in range(self.robot_num):
            x = x_init[:, [i]]
            self.robots.append(
                RobotCart(
                    i,
                    x,
                    yaw,
                    fov,
                    robot_num - 1,
                    angle_goals[i, :],
                    color[i],
                    ALPHA_B,
                    ALPHA_D,
                )
            )

        self.goal_achieved = np.full(
            (1, 3), False, dtype=bool
        )  # plan to use this in the future

    def update_neighbors(self, id):
        for i in range(self.robot_num):
            if i != id:  # remain None
                self.neighbors[i, :, id] = self.robots[id].x.reshape((2,))

    def run(self, show_plot=False):

        if show_plot:
            plt.ion()
            fig, ax = plt.subplots(figsize=(10, 8))  # 10, 8 for recreate_plot 5
            ax.set_xlabel("X-axis", fontsize=12)
            ax.set_ylabel("Y-axis", fontsize=12)
            ax.set_xlim(-25, 25)  # -22, 3 for recreate_plot 5
            ax.set_ylim(-25, 25)
            ax.grid(True, linestyle="--", alpha=0.7)
            ax.axhline(0, color="black", linewidth=0.5)
            ax.axvline(0, color="black", linewidth=0.5)

        while True:  # not self.goal_achieved.any():
            self.x_prev = self.x + 0.0
            for i in range(self.robot_num):
                neighbor_location = self.neighbors[i, :, :]
                neighbor_location_trimmed = np.zeros(
                    (self.dim, self.robot_num - 1)
                )  # excluding itself
                counter = 0
                for j in range(self.robot_num):
                    if j != i:
                        neighbor_location_trimmed[:, [counter]] = neighbor_location[
                            :, [j]
                        ]
                        counter = counter + 1
                self.robots[i].run_step(neighbor_location_trimmed)
                self.x[:, [i]] = self.robots[i].x  # update current locatinos of robots
                self.update_neighbors(i)
                if show_plot:
                    self.robots[i].spawn()
                    plt.pause(0.05)
                    plt.draw()
            self.steps += 1
            if (
                sum(np.sqrt(sum(np.square(self.x - self.x_prev)))) < 0.01
            ):  # sum of all distance changes
                global SUCCESS_COUNT
                SUCCESS_COUNT = SUCCESS_COUNT + 1
                print("Succeeded!")
                break
            elif self.steps > 300:  # if run for too long, probably diverges
                print("Failed!")
                break

        if show_plot:
            for i in range(self.robot_num):
                plt.plot(
                    self.robots[i].x[0],
                    self.robots[i].x[1],
                    marker="*",
                    ms=10,
                    mec="#FFDB58",
                    mfc="#FFDB58",
                )
            plt.ioff()
            # plt.show()


# For testing
SUCCESS_COUNT = 0
FAILURE_COUNT = 0
TEST_NUM = 1000
config1 = [pi / 3, 2 * pi / 3, 0]
config2 = [0, pi / 2, -pi / 4]


def test_formation_control():
    for i in range(TEST_NUM):
        envi = TwoDimensionEnvi(3, None, config1)
        envi.run()
    print("Success rate = " + str(SUCCESS_COUNT / TEST_NUM))


def recreate_plots(plot_id=None):
    """
    recreate plots in the report for algorithm 2
    """
    if plot_id is None:  # run all
        starts = {
            1: {  # config1_success
                "start": np.array([[-7.5, -2.6, 0.0], [-1.1, -3.1, -3.2]]),
                "config": config1,
            },
            2: {  # config1_failure
                "start": np.array([[0.5, -1.0, 0.0], [-4.3, 2.0, -3.2]]),
                "config": config1,
            },
            3: {  # config2_success
                "start": np.array([[0.6, 2.1, 4.6], [0.4, 8.8, -2.6]]),
                "config": config2,
            },
            4: {  # config2_failure
                "start": np.array([[7.3, 7.3, 4.8], [-1.3, 1.25, 3.8]]),
                "config": config2,
            },
            5: {  # special_case1
                "start": np.array([[-7.9, -0.5, 1.8], [6.8, 1.0, -2.6]]),
                "config": config1,
            },
            6: {  # special_case2
                "start": np.array([[1.8, -6.0, 1.8], [-4.3, 1.0, 1.0]]),
                "config": config2,
            },
        }
        for id in starts:
            envi = TwoDimensionEnvi(3, starts[id]["start"], starts[id]["config"])
            envi.run(show_plot=True)
    else:
        envi = TwoDimensionEnvi(3, starts[plot_id]["start"], starts[plot_id]["config"])
        envi.run(show_plot=True)


def get_command(bot_id):
    """
    Determines the linear and angular velocities for the robot with ID bot_id
    """

    global target_found
    angle_tol = 0.07
    epsilon = 1e-6  # Small value to avoid divide by 0
    msg = [0.0, 0.0]  # linear x and angular z velocities

    try:
        if target_angles[bot_id].size == 0 or bearings_1[bot_id].size == 0:
            print("error")
            return msg

        target_indicies = np.where(target_angles[bot_id] >= 0)

        for j, visible in enumerate(visibility_matrix[bot_id]):
            if visible:
                target_found[j] = True
        beta_1_c = bearings_1[bot_id][target_indicies][0]
        beta_1_c = beta_1_c + epsilon if beta_1_c % pi / 2 == 0 else beta_1_c
        beta_2_c = bearings_1[bot_id][target_indicies][1]
        beta_2_c = beta_2_c + epsilon if beta_2_c % pi / 2 == 0 else beta_2_c
        beta_r = target_angles[target_indicies[0][0]][target_indicies[0][1]]
        beta_r = beta_r + epsilon if beta_r % pi / 2 == 0 else beta_r

        beta_1_t = target_angles[bot_id][target_indicies][0]
        beta_1_t = beta_1_t + epsilon if beta_1_t % pi / 2 == 0 else beta_1_t
        beta_2_t = target_angles[bot_id][target_indicies][1]
        beta_2_t = beta_2_t + epsilon if beta_2_t % pi / 2 == 0 else beta_2_t

        delta_x = (sin(beta_r) - tan(beta_2_t) * cos(beta_r)) / (
            tan(beta_2_c) - tan(beta_2_t) + epsilon
        ) - (sin(beta_r) - tan(beta_1_t) * cos(beta_r)) / (
            tan(beta_1_c) - tan(beta_1_t) + epsilon
        )

        delta_y = tan(beta_2_c) * (sin(beta_r) - tan(beta_2_t) * cos(beta_r)) / (
            tan(beta_2_c) - tan(beta_2_t) + epsilon
        ) - tan(beta_1_c) * (sin(beta_r) - tan(beta_1_t) * cos(beta_r)) / (
            tan(beta_1_c) - tan(beta_1_t) + epsilon
        )

        nav_angle = (arctan2(delta_y, delta_x) + 2 * pi) % (2 * pi)

        if nav_angle < beta_2_t or (beta_2_t + np.pi > nav_angle > beta_1_t + np.pi):
            nav_angle = 2 * pi - nav_angle

        if not all(target_found[target_indicies]):
            print("all targets not found")
            msg[1] = -3 * ANG_SPEED_1

        elif all(
            abs(
                target_angles[bot_id][target_indicies]
                - bearings_1[bot_id][target_indicies]
            )
            <= angle_tol
        ):
            # print(f"target position reached for Robot {bot_id}")
            bots_converged[bot_id] = True

        elif abs(bot_orientations[bot_id] - nav_angle) < angle_tol:
            bots_converged[bot_id] = False
            bearings_1[bot_id][target_indicies].fill(-1)
            msg[0] = LIN_SPEED_1
            target_found = np.full(NUM_BOTS, False)

        elif bot_orientations[bot_id] < nav_angle + angle_tol:
            bots_converged[bot_id] = False
            if nav_angle - bot_orientations[bot_id] < pi:
                msg[1] = PID_P * abs(nav_angle - bot_orientations[bot_id]) * ANG_SPEED_1
            else:
                msg[1] = (
                    -PID_P * abs(nav_angle - bot_orientations[bot_id]) * ANG_SPEED_1
                )

        elif bot_orientations[bot_id] > nav_angle - angle_tol:
            bots_converged[bot_id] = False
            if bot_orientations[bot_id] - nav_angle < pi:
                msg[1] = (
                    -PID_P * abs(nav_angle - bot_orientations[bot_id]) * ANG_SPEED_1
                )
            else:
                msg[1] = PID_P * abs(nav_angle - bot_orientations[bot_id]) * ANG_SPEED_1

    except Exception as e:
        print(e)
        pass

    return msg


def move_1(bot_ids):
    """
    Moves the Robot with ID bot_id based on the command from get_command()
    """
    for bot_id in bot_ids:
        command = get_command(bot_id)

        bot_orientations[bot_id] += command[1] * TIME_STEP_1
        bot_orientations[bot_id] = (bot_orientations[bot_id] + 2 * pi) % (2 * pi)

        bot_x_coords[bot_id] += command[0] * TIME_STEP_1 * cos(bot_orientations[bot_id])
        bot_y_coords[bot_id] += command[0] * TIME_STEP_1 * sin(bot_orientations[bot_id])


def calc_angles():
    """
    Calculates the angles between robots for all combinations of robots.
    """

    for bot_id in range(NUM_BOTS):
        bot_location = np.array([bot_x_coords[bot_id], bot_y_coords[bot_id]])
        neighbor_locations_x = np.copy(bot_x_coords)
        neighbor_locations_y = np.copy(bot_y_coords)
        neighbor_locations_x[bot_id] = None
        neighbor_locations_y[bot_id] = None

        for neighbor in range(NUM_BOTS):
            if np.isnan(neighbor_locations_x[neighbor]):
                vision_angles[bot_id][neighbor] = -1
                bearings_1[bot_id][neighbor] = -1
            else:
                artificial_point = np.array(
                    [
                        bot_location[0] + cos(bot_orientations[bot_id]),
                        bot_location[1] + sin(bot_orientations[bot_id]),
                    ]
                )
                line_one = artificial_point - bot_location
                line_two = (
                    np.array(
                        [
                            neighbor_locations_x[neighbor],
                            neighbor_locations_y[neighbor],
                        ]
                    )
                    - bot_location
                )
                vision_angles[bot_id][neighbor] = (
                    (
                        arctan2(line_two[1], line_two[0])
                        - arctan2(line_one[1], line_one[0])
                    )
                    + 2 * pi
                ) % (2 * pi)

                bearings_1[bot_id][neighbor] = (
                    vision_angles[bot_id][neighbor] + bot_orientations[bot_id] + 2 * pi
                ) % (2 * pi)

                if vision_angles[bot_id][neighbor] <= pi:
                    visibility_matrix[bot_id][neighbor] = vision_angles[bot_id][
                        neighbor
                    ] <= (ROBOT_FOV / 2)
                else:
                    visibility_matrix[bot_id][neighbor] = (2 * pi) - vision_angles[
                        bot_id
                    ][neighbor] <= (ROBOT_FOV / 2)


def init_sim():
    """
    initializes all standard variables
    """
    global bot_x_coords, bot_y_coords, bot_orientations, bots_converged, vision_angles
    global bearings_1, visibility_matrix, target_found
    # Randomizes the starting positions of the robots
    bot_x_coords = np.random.uniform(-10, 10, (NUM_BOTS))
    bot_y_coords = np.random.uniform(-10, 10, (NUM_BOTS))
    # Sets all robots to face positive y initially
    bot_orientations = np.full(NUM_BOTS, pi)
    # Tracking which robots have reached targets
    bots_converged = np.full(NUM_BOTS, True)
    # Stores angles from bot to bot within the bot's frame
    vision_angles = np.full((NUM_BOTS, NUM_BOTS), -1.0)
    # Stores bearings from bot to bot w.r.t +x (-1.0 on the diagonal and any unknown bearings)
    bearings_1 = np.full((NUM_BOTS, NUM_BOTS), -1.0)
    # Stores the bot to bot visibility based on the FOV
    visibility_matrix = np.full((NUM_BOTS, NUM_BOTS), False)
    # Updates when moving to know if a robot has seen another bot at this location
    target_found = np.full(NUM_BOTS, False)
    # Counter to check successful sims


def init_plot():
    """
    Initialize figure
    """
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlabel("X-axis", fontsize=12)
    ax.set_ylabel("Y-axis", fontsize=12)
    ax.set_xlim(-25, 25)
    ax.set_ylim(-25, 25)
    ax.grid(True, linestyle="--", alpha=0.7)
    ax.axhline(0, color="black", linewidth=0.5)
    ax.axvline(0, color="black", linewidth=0.5)
    return fig, ax


def run_sim(moving_bots, verbose=False):
    """
    Runs and plots the simulation.
    """
    fig, ax = init_plot()
    bot_plots = [
        ax.plot([], [], color="blue", marker=(3, 0, 0), label=f"Robot {i}")[0]
        for i in range(NUM_BOTS)
    ]
    bot_texts = [ax.text(0, 0, "", fontsize=10) for _ in range(NUM_BOTS)]

    trails_x = [[] for _ in range(NUM_BOTS)]
    trails_y = [[] for _ in range(NUM_BOTS)]
    trail_plots = [
        ax.plot([], [], color="blue", linestyle="--", alpha=0.5)[0]
        for _ in range(NUM_BOTS)
    ]

    steps = 0

    while True:
        calc_angles()

        for i, bot_plot in enumerate(bot_plots):
            bot_plot.set_data([bot_x_coords[i]], [bot_y_coords[i]])
            bot_plot.set_marker((3, 0, np.rad2deg(bot_orientations[i])))

            trails_x[i].append(bot_x_coords[i])
            trails_y[i].append(bot_y_coords[i])

            trail_plots[i].set_data(trails_x[i], trails_y[i])

            bot_texts[i].set_position((bot_x_coords[i] + 0.2, bot_y_coords[i]))
            bot_texts[i].set_text(BOT_NAMES[i])

            move_1(moving_bots)
            if verbose:
                plt.draw()
                plt.pause(0.05)
        steps += 1

        if all(bots_converged):
            if verbose:
                print("Success")
            break
        if steps >= 250:
            if verbose:
                print("Failed")
            break


if __name__ == "__main__":
    verbose = True

    # Config 1
    target_angles = deg2rad(
        np.array([[-1.0, 0.0, 45.0], [180.0, -1.0, 135.0], [225.0, 315.0, -1.0]])
    )

    # Success one bot
    init_sim()
    bot_x_coords[0] = -7
    bot_y_coords[0] = -3
    bot_x_coords[1] = 5
    bot_y_coords[1] = 5
    bot_x_coords[2] = 0
    bot_y_coords[2] = 10
    run_sim([0], verbose)

    # Failure one bot
    init_sim()
    bot_x_coords[0] = 10
    bot_y_coords[0] = 10
    bot_x_coords[1] = 5
    bot_y_coords[1] = 5
    bot_x_coords[2] = 0
    bot_y_coords[2] = 10
    run_sim([0], verbose)

    # Success two bots
    init_sim()
    bot_x_coords[0] = -7
    bot_y_coords[0] = 3
    bot_x_coords[1] = 7
    bot_y_coords[1] = 7
    bot_x_coords[2] = 0
    bot_y_coords[2] = 10
    run_sim([0, 1], verbose)

    # Failure two bots
    init_sim()
    bot_x_coords[0] = 7
    bot_y_coords[0] = 7
    bot_x_coords[1] = -7
    bot_y_coords[1] = 3
    bot_x_coords[2] = 0
    bot_y_coords[2] = 10
    run_sim([0, 1], verbose)

    # Success three bots
    init_sim()
    bot_x_coords[0] = -7
    bot_y_coords[0] = 3
    bot_x_coords[1] = 7
    bot_y_coords[1] = 7
    bot_x_coords[2] = -2
    bot_y_coords[2] = 12
    run_sim([0, 1, 2], verbose)

    # Failure three bots
    init_sim()
    bot_x_coords[0] = 7
    bot_y_coords[0] = 7
    bot_x_coords[1] = -7
    bot_y_coords[1] = 3
    bot_x_coords[2] = -2
    bot_y_coords[2] = -1
    run_sim([0, 1, 2], verbose)

    # Config 2
    target_angles = deg2rad(
        np.array(
            [
                [-1.0, 344.0546, 11.3099],
                [164.0546, -1.0, 53.1301],
                [191.3099, 233.1301, -1.0],
            ]
        )
    )

    # Success one bot
    init_sim()
    bot_x_coords[0] = -2
    bot_y_coords[0] = 5
    bot_x_coords[1] = 2
    bot_y_coords[1] = 2
    bot_x_coords[2] = 5
    bot_y_coords[2] = 6
    run_sim([0], verbose)

    # Failure one bot
    init_sim()
    bot_x_coords[0] = 6
    bot_y_coords[0] = 3
    bot_x_coords[1] = 2
    bot_y_coords[1] = 2
    bot_x_coords[2] = 5
    bot_y_coords[2] = 6
    run_sim([0], verbose)

    # Success two bots
    init_sim()
    bot_x_coords[0] = -4
    bot_y_coords[0] = 3
    bot_x_coords[1] = 3
    bot_y_coords[1] = 1
    bot_x_coords[2] = 5
    bot_y_coords[2] = 6
    run_sim([0, 1], verbose)

    # Failure two bots
    init_sim()
    bot_x_coords[0] = 0
    bot_y_coords[0] = -2
    bot_x_coords[1] = -5
    bot_y_coords[1] = 2
    bot_x_coords[2] = 5
    bot_y_coords[2] = 6
    run_sim([0, 1], verbose)

    # Success three bots
    init_sim()
    bot_x_coords[0] = -8
    bot_y_coords[0] = 5.5
    bot_x_coords[1] = 6
    bot_y_coords[1] = 3
    bot_x_coords[2] = 7
    bot_y_coords[2] = 8
    run_sim([0, 1, 2], verbose)

    # Failure three bots
    init_sim()
    bot_x_coords[0] = 7
    bot_y_coords[0] = 4
    bot_x_coords[1] = -4
    bot_y_coords[1] = 6
    bot_x_coords[2] = 0
    bot_y_coords[2] = 4
    run_sim([0, 1, 2], verbose)

    recreate_plots()

    plt.show()
