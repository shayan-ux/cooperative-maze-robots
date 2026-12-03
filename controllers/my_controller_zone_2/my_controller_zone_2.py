"""my_controller_zone_2 controller"""

from controller import Robot, Keyboard
import math

# Constants
MAX_SPEED = 6.28  # rad/s (e-puck max speed)
ACCELERATION = 0.1  # speed increase per timestep when holding key
TURN_RATIO = 0.7  # ratio of turning speed compared to forward speed
DISPLAY_SCALE = 50  # pixels per meter for lidar visualization

def draw_lidar_data(ranges, fov, display, display_width, display_height, scale):
    """
    Visualize lidar data on the display device for Zone 2
    Args:
        ranges: List of lidar distance measurements
        fov: Field of view of the lidar in radians
        display: Webots display device reference
        display_width: Width of display in pixels
        display_height: Height of display in pixels
        scale: Scaling factor for visualization
    """
    center_x = display_width // 2
    center_y = display_height // 2

    # Clear the display with white background
    display.setColor(0xFFFFFF)
    display.fillRectangle(0, 0, display_width, display_height)

    # Draw zone identifier
    display.setColor(0x000000)  # Black text
    display.setFont("Arial", 6, True)
    display.drawText('Zone 2', 0, 0)

    # Draw lidar points (red for Zone 2)
    display.setColor(0xFF0000)
    num_points = len(ranges)

    for i in range(num_points):
        angle = -fov/2 + i * (fov/(num_points-1))
        distance = ranges[i]

        if math.isfinite(distance):
            # Convert polar to Cartesian coordinates
            x = distance * math.sin(angle)
            y = distance * math.cos(angle)

            # Convert to display coordinates
            px = center_x + int(x * scale)
            py = center_y - int(y * scale)  # Y axis is inverted in display

            if 0 <= px < display_width and 0 <= py < display_height:
                display.drawPixel(px, py)

def clamp(value, min_val, max_val):
    """Clamp a value between min and max bounds"""
    return max(min(value, max_val), min_val)

def is_key_pressed(key, expected_keys):
    """Check if any of the expected keys is pressed"""
    return any(key == ord(k) for k in expected_keys)

def get_compass_heading(compass_values):
    """Calculate compass heading in radians from compass values"""
    rad = math.atan2(compass_values[0], compass_values[1])
    return rad if rad >= 0 else rad + 2*math.pi

# Create the Robot instance
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Initialize keyboard control
keyboard = Keyboard()
keyboard.enable(timestep)

# Initialize LEDs
leds = [robot.getDevice(f'led{i}') for i in range(8)]

# Initialize motors
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# Initialize lidar
lidar = robot.getDevice('Hokuyo URG-04LX')
lidar.enable(timestep)
lidar.enablePointCloud()

# Initialize display
display = robot.getDevice('display_zone_2')
display_width = display.getWidth()
display_height = display.getHeight()

# Initialize ground sensors
gs = [robot.getDevice(f'gs{i}') for i in range(3)]
for sensor in gs:
    sensor.enable(timestep)

# Initialize GPS
gps = robot.getDevice('gps')
gps.enable(timestep)

# Initialize Compass
compass = robot.getDevice('compass')
compass.enable(timestep)

# Movement control variables
current_forward_speed = 0.0
current_turn_speed = 0.0
forward_active = False
turn_active = False

# Main control loop
while robot.step(timestep) != -1:
    # Process lidar data and visualization
    ranges = lidar.getRangeImage()
    fov = lidar.getFov()
    draw_lidar_data(ranges, fov, display, display_width, display_height, DISPLAY_SCALE)

    # Read all sensors
    gs_values = [sensor.getValue() for sensor in gs]
    gps_values = gps.getValues()
    compass_values = compass.getValues()
    heading = get_compass_heading(compass_values)

    # Print sensor readings
    #print(f'--- Zone 2 Sensor Readings ---')
    #print(f'Ground Sensors: {[f"{v:.2f}" for v in gs_values]}')
    #print(f'GPS Position: X={gps_values[0]:.2f}, Y={gps_values[1]:.2f}, Z={gps_values[2]:.2f}')
    #print(f'Compass Heading: {math.degrees(heading):.1f}°')
    #print('-----------------------------')

    # Handle keyboard input (WASD controls)
    key = keyboard.getKey()

    # Forward/backward movement control
    if is_key_pressed(key, ['W', 'w']):
        current_forward_speed = min(current_forward_speed + ACCELERATION, MAX_SPEED)
        forward_active = True
    elif is_key_pressed(key, ['S', 's']):
        current_forward_speed = max(current_forward_speed - ACCELERATION, -MAX_SPEED)
        forward_active = True
    elif forward_active:  # Key released
        current_forward_speed = 0.0
        forward_active = False

    # Turning control
    if is_key_pressed(key, ['D', 'd']):
        current_turn_speed = min(current_turn_speed + ACCELERATION, MAX_SPEED * TURN_RATIO)
        turn_active = True
    elif is_key_pressed(key, ['A', 'a']):
        current_turn_speed = max(current_turn_speed - ACCELERATION, -MAX_SPEED * TURN_RATIO)
        turn_active = True
    elif turn_active:  # Key released
        current_turn_speed = 0.0
        turn_active = False

    # Calculate and set motor speeds
    left_speed = clamp(current_forward_speed + current_turn_speed, -MAX_SPEED, MAX_SPEED)
    right_speed = clamp(current_forward_speed - current_turn_speed, -MAX_SPEED, MAX_SPEED)

    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)
