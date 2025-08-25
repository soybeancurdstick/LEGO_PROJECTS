#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, GyroSensor, UltrasonicSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait, StopWatch
from pybricks.media.ev3dev import SoundFile, ImageFile

# Initialize the EV3 brick.
ev3 = EV3Brick()

# Initialize the motors connected to the drive wheels.
left_motor = Motor(Port.D)
right_motor = Motor(Port.A)

# Initialize the gyro sensor for balancing.
gyro_sensor = GyroSensor(Port.S2)

# Initialize the ultrasonic sensor for obstacle detection.
ultrasonic_sensor = UltrasonicSensor(Port.S4)

# Initialize timers.
fall_timer = StopWatch()
single_loop_timer = StopWatch()
control_loop_timer = StopWatch()

# Constants
GYRO_CALIBRATION_LOOP_COUNT = 200
GYRO_OFFSET_FACTOR = 0.0005
TARGET_LOOP_PERIOD = 15  # ms

def move_forward():
    """Returns a constant speed for moving forward."""
    return 80, 0  # Speed forward (50), No steering (0)

def stop_motors():
    """Stops both motors."""
    left_motor.stop()
    right_motor.stop()

# Calibrate gyro sensor
while True:
    gyro_minimum_rate, gyro_maximum_rate = 440, -440
    gyro_sum = 0
    for _ in range(GYRO_CALIBRATION_LOOP_COUNT):
        gyro_sensor_value = gyro_sensor.speed()
        gyro_sum += gyro_sensor_value
        if gyro_sensor_value > gyro_maximum_rate:
            gyro_maximum_rate = gyro_sensor_value
        if gyro_sensor_value < gyro_minimum_rate:
            gyro_minimum_rate = gyro_sensor_value
        wait(5)
    if gyro_maximum_rate - gyro_minimum_rate < 2:
        break

gyro_offset = gyro_sum / GYRO_CALIBRATION_LOOP_COUNT

# Indicate ready state
ev3.speaker.play_file(SoundFile.SPEED_UP)
ev3.screen.load_image(ImageFile.AWAKE)
ev3.light.on(Color.GREEN)

# Main control loop
while True:
    single_loop_timer.reset()

    # Control loop timing
    if control_loop_timer.time() == 0:
        average_control_loop_period = TARGET_LOOP_PERIOD / 1000
        control_loop_timer.reset()
    else:
        average_control_loop_period = control_loop_timer.time() / 1000

    # Read gyro sensor
    gyro_sensor_value = gyro_sensor.speed()
    gyro_offset = (1 - GYRO_OFFSET_FACTOR) * gyro_offset + GYRO_OFFSET_FACTOR * gyro_sensor_value
    robot_body_rate = gyro_sensor_value - gyro_offset

    # Get movement speed
    drive_speed, steering = move_forward()

    # Balance control calculations
    output_power = (-0.01 * drive_speed) + (0.8 * robot_body_rate)
    output_power = max(min(output_power, 100), -100)  # Limit between -100 and 100

    # Set motor speeds
    left_motor.dc(output_power - 0.1 * steering)
    right_motor.dc(output_power + 0.1 * steering)

    # Check for falling
    if abs(output_power) < 100:
        fall_timer.reset()
    elif fall_timer.time() > 1000:
        break  # Stop if fallen

    # Keep loop timing consistent
    wait(TARGET_LOOP_PERIOD - single_loop_timer.time())

# If robot falls, stop motors
stop_motors()
ev3.light.on(Color.RED)
ev3.screen.load_image(ImageFile.KNOCKED_OUT)
ev3.speaker.play_file(SoundFile.SPEED_DOWN)
wait(3000)
