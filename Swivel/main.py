#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                               InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile
from ucollections import namedtuple


# Initialize the EV3 brick.
ev3 = EV3Brick()

# Initialize the motors
left_motor = Motor(Port.D)
right_motor = Motor(Port.A)
ultra_motor=Motor(Port.B)
steer_pair = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=114)


# Initialize the gyro sensors
gyro_sensor = GyroSensor(Port.S2)
ultrasonic_sensor = UltrasonicSensor(Port.S4)


# Initialize the timers.
fall_timer = StopWatch()
single_loop_timer = StopWatch()
control_loop_timer = StopWatch()
action_timer = StopWatch()
swivel_timer = StopWatch()
ultra_facing = "left"


# Constants
GYRO_CALIBRATION_LOOP_COUNT = 50
GYRO_OFFSET_FACTOR = 0.0005
TARGET_LOOP_PERIOD = 15  # ms
DISTANCE=400
SPEED = 200
DESIRED_DIST=600
TOLERANCE=50
DISTANCE_OBJECT = 400
WALL_SWIVEL_DURATION = 7000     # 7 seconds facing left
FORWARD_SWIVEL_DURATION = 7000

# Actions will be used to change which way the robot drives.
Action = namedtuple('Action ', ['drive_speed', 'steering'])

# These are the pre-defined actions
STOP = Action(drive_speed=0, steering=0)
FORWARD_FAST = Action(drive_speed=SPEED, steering=0)
FORWARD_SLOW = Action(drive_speed=100, steering=0)
BACKWARD_SLOW = Action(drive_speed=-100, steering=0)

#scan to find best direction to go:
def scan():
   m_ang = 120
   i_ang = 15
   angle = i_ang
   dst1=0
   dst2=0
   count = 1


   # Scan to the right
   while i_ang * count < m_ang:
       angle = i_ang * count
       action_timer.reset()
       while action_timer.time()< 1000:  # let it turn for 300 ms
           yield Action(drive_speed=0, steering=angle)
       distance = ultrasonic_sensor.distance()
       if distance > dst1:
           dst1 = distance
       count += 1


  # Return to center from right
   action_timer.reset()
   while action_timer.time()< 2000:
       yield Action(drive_speed=0, steering=-angle)


   # Reset count for left scan
   count = 1


       # Scan to the left
   while i_ang * count < m_ang:
       angle = i_ang * count
       action_timer.reset()
       while action_timer.time()< 1000:
           yield Action(drive_speed=0, steering=-angle)
       distance = ultrasonic_sensor.distance()
       if distance > dst2:
           dst2 = distance
       count += 1


     # Return to center from left
   action_timer.reset()
   while action_timer.time()< 2000:
       yield Action(drive_speed=0, steering=angle)


   print(dst1)
   print(dst2)


   return dst1, dst2


def update_action():
    global ultra_facing
    while True:
        # Get the distance from the ultrasonic sensor
        distance = ultrasonic_sensor.distance()
        
        # Handle behavior when facing left
        if ultra_facing == "left":
            if distance > DESIRED_DIST + TOLERANCE:
                print("Too far from wall, turning left")
                yield Action(drive_speed=100, steering=12)  # gentle left
            elif distance < DESIRED_DIST - TOLERANCE:
                print("Too close to wall, turning right")
                yield Action(drive_speed=100, steering=-12)  # gentle right
            else:
                print("Distance is just right:", distance)
                yield FORWARD_FAST

        # Handle behavior when facing forward
        elif ultra_facing == "forward":
            if distance < DISTANCE_OBJECT:
                print("Obstacle detected in front")
                # Stop and back up
                yield STOP
                action_timer.reset()
                while action_timer.time() < 2000:
                    yield BACKWARD_SLOW

                dst1, dst2 = yield from scan()

                # Decide which way to turn based on the scan results
                if dst1 > dst2:
                    print("Blockage on left, going right")
                    action_timer.reset()
                    while action_timer.time() < 2000:
                        yield Action(drive_speed=0, steering=105)  # turn right
                else:
                    print("Blockage on right, going left")
                    action_timer.reset()
                    while action_timer.time() < 2000:
                        yield Action(drive_speed=0, steering=-105)  # turn left
            else:
                print("Path ahead is clear")
                #ultra_facing = "left"  # Turn to face the left wall
                yield FORWARD_FAST

        # Handle swiveling between left and forward
        if ultra_facing == "left" and swivel_timer.time() >= WALL_SWIVEL_DURATION:
            ultra_motor.run_target(200, 90)
            ultra_facing = "forward"
            swivel_timer.reset()

        elif ultra_facing == "forward" and swivel_timer.time() >= FORWARD_SWIVEL_DURATION:
            ultra_motor.run_target(200, 0)
            ultra_facing = "left"
            swivel_timer.reset()

        # Delay loop to prevent high CPU usage
        action_timer.reset()
        while action_timer.time() < 100:
            yield


def stop_action():
    ev3.speaker.beep(0, -1)

while True:

    # Reset the sensors and variables.
    left_motor.reset_angle(0)
    right_motor.reset_angle(0)
    fall_timer.reset()

    motor_position_sum = 0
    wheel_angle = 0
    motor_position_change = [0, 0, 0, 0]
    drive_speed, steering = 0, 0
    control_loop_count = 0
    robot_body_angle = -0.25

    # Since update_action() is a generator 
    action_task = update_action()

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

    # Main control loop for balancing the robot.
    while True:
        # This timer measures how long a single loop takes. Used
        # to help keep the loop time consistent
        single_loop_timer.reset()

        # This calculates the average control loop period.
        if control_loop_count == 0:
            # The first time through the loop.
            # avoid diving by 0
            average_control_loop_period = TARGET_LOOP_PERIOD / 1000 #convert to seconds
            control_loop_timer.reset()
        else:
            average_control_loop_period = (control_loop_timer.time() / 1000 /
                                           control_loop_count) #total time to seconds divided by num of loops so far
        control_loop_count += 1

        # calculate robot body angle and speed
        gyro_sensor_value = gyro_sensor.speed()
        gyro_offset *= (1 - GYRO_OFFSET_FACTOR)
        gyro_offset += GYRO_OFFSET_FACTOR * gyro_sensor_value
        robot_body_rate = gyro_sensor_value - gyro_offset
        robot_body_angle += robot_body_rate * average_control_loop_period

        # calculate wheel angle and speed
        left_motor_angle = left_motor.angle()
        right_motor_angle = right_motor.angle()
        previous_motor_sum = motor_position_sum
        motor_position_sum = left_motor_angle + right_motor_angle
        change = motor_position_sum - previous_motor_sum
        motor_position_change.insert(0, change)
        del motor_position_change[-1]
        wheel_angle += change - drive_speed * average_control_loop_period
        wheel_rate = sum(motor_position_change) / 4 / average_control_loop_period

        # This is the main control feedback calculation.
        output_power = (-0.01 * drive_speed) + (0.8 * robot_body_rate +
                                                15 * robot_body_angle +
                                                0.08 * wheel_rate +
                                                0.12 * wheel_angle)
        if output_power > 100:
            output_power = 100
        elif output_power < -100:
            output_power = -100

        # Drive the motors.
        left_motor.dc(output_power - 0.1 * steering)
        right_motor.dc(output_power + 0.1 * steering)

        # Check if robot fell down. 
        # If the output speed is +/-100% for more than one second, robot fell
        if abs(output_power) < 100:
            fall_timer.reset()
        elif fall_timer.time() > 1000:
            break

        # Since update_action() is a generator 
        action_task = update_action()
        # This runs update_action() until the next "yield" statement.
        action = next(action_task)
        if action is not None:
            drive_speed, steering = action

        # Make sure loop time is at least TARGET_LOOP_PERIOD.
        wait(TARGET_LOOP_PERIOD - single_loop_timer.time())

    # Robot fell over handler.
    # Stop all of the motors.
    stop_action()
    left_motor.stop()
    right_motor.stop()

    # Wait for a few seconds before trying to balance again.
    wait(3000)