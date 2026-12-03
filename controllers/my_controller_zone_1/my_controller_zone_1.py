# -*- coding: utf-8 -*-
import math
from controller import Robot, Lidar, Compass, GPS, LED, Motor

# ================================================
# 1. CONSTANTS AND GLOBAL VARIABLES INITIALIZATION
# ================================================

TIME_STEP = 32
MAX_SPEED = 6.28
WHEEL_RADIUS = 0.0205
AXLE_LENGTH = 0.052
TILE_SIZE = 0.25

class State:
    IDLE = "idle"
    ROTATING = "rotating"
    MOVING = "moving"
    MOVING_BACKWARD = "moving_backward"
    JUNCTION_ANALYSIS = "junction_analysis"
    BACKTRACKING = "backtracking"
    FINISHED = "finished"

robot = Robot()
state = State.JUNCTION_ANALYSIS
path_stack = []
visited_coords = set()
root_node = None
current_node = None
rotation_pid = None
move_pid = None
target_angle = 0.0
move_target_distance = 0.0
initial_encoder_values = [0, 0]
alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
alphabet_idx = 0
analysis_counter = 0
max_analysis_attempts = 3
stuck_position = None
rotation_start_time = 0
rotation_timeout = 5.0

# ================================================
# 2. DEVICE INITIALIZATION
# ================================================

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

left_encoder = left_motor.getPositionSensor()
right_encoder = right_motor.getPositionSensor()
left_encoder.enable(TIME_STEP)
right_encoder.enable(TIME_STEP)

lidar = robot.getDevice('Hokuyo URG-04LX')
lidar.enable(TIME_STEP)
lidar.enablePointCloud()

compass = robot.getDevice('compass')
compass.enable(TIME_STEP)

gps = robot.getDevice('gps')
gps.enable(TIME_STEP)

gs = [robot.getDevice(f'gs{i}') for i in range(3)]
for sensor in gs:
    sensor.enable(TIME_STEP)

leds = [robot.getDevice(f'led{i}') for i in range(10)]

# ================================================
# 3. HELPER CLASSES
# ================================================

class TreeNode:
    def __init__(self, name, parent=None, coord=(0, 0)):
        self.name = name
        self.parent = parent
        self.children = []
        self.coord = coord
    def add_child(self, child_node):
        self.children.append(child_node)

class PIDController:
    def __init__(self, kp, ki, kd, setpoint):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.setpoint = setpoint
        self.prev_error = 0.0
        self.integral = 0.0
    def compute(self, current_value, dt):
        error = self.setpoint - current_value
        if abs(error) > math.pi: error -= 2 * math.pi if error > 0 else -2 * math.pi
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

# ================================================
# 4. HELPER AND UTILITY FUNCTIONS
# ================================================

def get_compass_heading():
    compass_val = compass.getValues()
    rad = math.atan2(compass_val[0], compass_val[1])
    return rad + math.pi

def move(left_speed, right_speed):
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

def set_all_leds(value):
    for led in leds: led.set(value)

def get_ground_color():
    gs_values = [s.getValue() for s in gs]
    avg_color = sum(gs_values) / len(gs_values)
    if 500 <= avg_color < 600:
        return "BLUE"
    elif avg_color >= 890:
        return "RED"
    else:
        return "WHITE"

def get_new_node_name():
    global alphabet_idx
    name = alphabet[alphabet_idx]
    alphabet_idx = (alphabet_idx + 1) % len(alphabet)
    return name

def round_gps_coords(coords, precision=2):
    return (round(coords[0], precision), round(coords[1], precision))

def get_open_paths_from_lidar():
    lidar_data = lidar.getRangeImage()
    num_rays = len(lidar_data)
    def get_avg_distance(start_idx, range_size=5):
        indices = [(start_idx + i) % num_rays for i in range(-range_size//2, range_size//2 + 1)]
        distances = [lidar_data[i] for i in indices]
        return sum(distances) / len(distances) if distances else float('inf')
    path_threshold = 0.20
    front_dist = get_avg_distance(num_rays // 2)
    right_dist = get_avg_distance(0)
    left_dist = get_avg_distance(num_rays - 1)
    print(f"Lidar distances - Front: {front_dist:.2f}, Right: {right_dist:.2f}, Left: {left_dist:.2f}")
    return {
        'front': front_dist if front_dist > path_threshold else None,
        'left':  left_dist if left_dist > path_threshold else None,
        'right': right_dist if right_dist > path_threshold else None,
    }

def check_collision_ahead():
    lidar_data = lidar.getRangeImage()
    num_rays = len(lidar_data)
    center = num_rays // 2
    front_distances = lidar_data[center-5:center+5]
    return min(front_distances) < 0.15

def is_in_corner():
    lidar_data = lidar.getRangeImage()
    num_rays = len(lidar_data)
    front = lidar_data[num_rays // 2]
    right = lidar_data[0]
    left = lidar_data[num_rays - 1]
    closed_directions = 0
    threshold = TILE_SIZE * 0.6
    if front < threshold: closed_directions += 1
    if right < threshold: closed_directions += 1
    if left < threshold: closed_directions += 1
    return closed_directions >= 2

# ================================================
# 5. MAIN LOGIC AND STATE MACHINE
# ================================================

rotation_pid = PIDController(kp=3.0, ki=0.05, kd=0.1, setpoint=0.0)
move_pid = PIDController(kp=0.5, ki=0.0, kd=0.0, setpoint=0.0)

while robot.step(TIME_STEP) != -1:
    dt = TIME_STEP / 1000.0
    current_heading = get_compass_heading()
    current_pos_raw = gps.getValues()
    current_pos = round_gps_coords(current_pos_raw)

    ground_color = get_ground_color()
    if ground_color == "RED":
        set_all_leds(1)
        print(f"Red tile detected at {current_pos}. Continuing exploration...")
    else:
        set_all_leds(0)

    if ground_color == "BLUE":
        print("Border detected! Stopping.")
        move(0, 0)
        state = State.FINISHED
        continue

    if state == State.FINISHED:
        move(0, 0)
        continue

    elif state == State.MOVING_BACKWARD:
        left_dist = (left_encoder.getValue() - initial_encoder_values[0]) * WHEEL_RADIUS
        right_dist = (right_encoder.getValue() - initial_encoder_values[1]) * WHEEL_RADIUS
        distance_traveled = abs((left_dist + right_dist) / 2.0)
        if distance_traveled >= move_target_distance:
            print("Finished moving backward. Re-analyzing junction.")
            move(0, 0)
            state = State.JUNCTION_ANALYSIS
        else:
            base_speed = -MAX_SPEED * 0.25
            move(base_speed, base_speed)

    elif state == State.JUNCTION_ANALYSIS:
        move(0, 0)
        if stuck_position == current_pos:
            analysis_counter += 1
            print(f"Analysis attempt {analysis_counter} at same position {current_pos}")
        else:
            analysis_counter = 1
            stuck_position = current_pos
        if analysis_counter >= max_analysis_attempts or is_in_corner():
            print("STUCK DETECTED! Forcing reverse movement to escape...")
            analysis_counter = 0
            state = State.MOVING_BACKWARD
            move_target_distance = TILE_SIZE / 2
            initial_encoder_values = [left_encoder.getValue(), right_encoder.getValue()]
            continue
        print(f"Analyzing junction at {current_pos}")
        if current_pos not in visited_coords:
            visited_coords.add(current_pos)
            if root_node is None:
                root_node = TreeNode(get_new_node_name(), coord=current_pos)
                current_node = root_node
                print(f"Created root node {current_node.name} at {current_pos}")
            else:
                parent_node = current_node
                new_node = TreeNode(get_new_node_name(), parent=parent_node, coord=current_pos)
                parent_node.add_child(new_node)
                current_node = new_node
                print(f"Created node {current_node.name}, child of {parent_node.name}")
        open_paths = get_open_paths_from_lidar()
        potential_moves = []
        if open_paths['front']: potential_moves.append({'angle': current_heading, 'distance': open_paths['front']})
        if open_paths['right']: potential_moves.append({'angle': (current_heading - math.pi/2) % (2*math.pi), 'distance': open_paths['right']})
        if open_paths['left']: potential_moves.append({'angle': (current_heading + math.pi/2) % (2*math.pi), 'distance': open_paths['left']})
        next_move_found = False
        for move_info in potential_moves:
            angle = move_info['angle']
            next_x = current_pos[0] + TILE_SIZE * math.cos(angle)
            next_y = current_pos[1] + TILE_SIZE * math.sin(angle)
            next_coord_est = round_gps_coords((next_x, next_y))
            if next_coord_est not in visited_coords:
                print(f"Found unvisited path towards {next_coord_est}. Rotating...")
                target_angle = angle
                move_target_distance = move_info['distance'] - 0.10
                if move_target_distance < 0.05:
                    print("Path is too short to move safely. Skipping.")
                    continue
                print(f"Target distance set to: {move_target_distance:.2f}m")
                path_stack.append(current_pos)
                state = State.ROTATING
                next_move_found = True
                break
        if not next_move_found:
            if path_stack:
                print("No new paths. Backtracking...")
                last_pos = path_stack.pop()
                dx = last_pos[0] - current_pos[0]
                dy = last_pos[1] - current_pos[1]
                target_angle = math.atan2(dy, dx)
                if target_angle < 0: target_angle += 2 * math.pi
                if current_node and current_node.parent: current_node = current_node.parent
                state = State.ROTATING
            else:
                print("Exploration complete!")
                state = State.FINISHED

    elif state == State.ROTATING:
        rotation_pid.setpoint = target_angle
        control_output = rotation_pid.compute(current_heading, dt)
        speed = max(min(control_output, MAX_SPEED/2), -MAX_SPEED/2)
        move(speed, -speed)
        error = abs(target_angle - current_heading)
        if error > math.pi: error = 2*math.pi - error
        if error < 0.05:
            print("Rotation complete.")
            move(0, 0)
            if check_collision_ahead():
                print("Obstacle detected ahead after rotation! Going back to analysis.")
                state = State.JUNCTION_ANALYSIS
            else:
                state = State.MOVING
                initial_encoder_values = [left_encoder.getValue(), right_encoder.getValue()]
                move_pid.setpoint = target_angle

    elif state == State.MOVING:
        if check_collision_ahead():
            print("Obstacle detected during movement! Stopping.")
            move(0, 0)
            state = State.JUNCTION_ANALYSIS
            continue
        left_dist = (left_encoder.getValue() - initial_encoder_values[0]) * WHEEL_RADIUS
        right_dist = (right_encoder.getValue() - initial_encoder_values[1]) * WHEEL_RADIUS
        distance_traveled = (left_dist + right_dist) / 2.0
        if distance_traveled >= move_target_distance:
            print(f"Moved {distance_traveled:.2f}m. Reached target.")
            move(0, 0)
            state = State.JUNCTION_ANALYSIS
        else:
            correction = move_pid.compute(current_heading, dt)
            base_speed = MAX_SPEED * 0.4
            move(base_speed - correction, base_speed + correction)
