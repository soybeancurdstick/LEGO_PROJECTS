#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                               InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile
from ucollections import namedtuple
import urandom


# Initialize the EV3 brick.
ev3 = EV3Brick()

# Initialize the motors connected to the drive wheels.
left_motor = Motor(Port.D)
right_motor = Motor(Port.A)
steer_pair = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=114)


# Initialize the gyro sensor. It is used to provide feedback for balancing the
# robot.
gyro_sensor = GyroSensor(Port.S2)

# Initialize the ultrasonic sensor. It is used to detect when the robot gets
# too close to an obstruction.
ultrasonic_sensor = UltrasonicSensor(Port.S4)

# Initialize the timers.
fall_timer = StopWatch()
single_loop_timer = StopWatch()
control_loop_timer = StopWatch()
action_timer = StopWatch()


# The following (UPPERCASE names) are constants


GYRO_CALIBRATION_LOOP_COUNT = 50
GYRO_OFFSET_FACTOR = 0.0005
TARGET_LOOP_PERIOD = 15  # ms
DISTANCE=300
SPEED = 300
# Actions will be used to change which way the robot drives.
Action = namedtuple('Action ', ['drive_speed', 'steering'])

# These are the pre-defined actions
STOP = Action(drive_speed=0, steering=0)
FORWARD_FAST = Action(drive_speed=300, steering=0)
FORWARD_SLOW = Action(drive_speed=40, steering=0)
BACKWARD_FAST = Action(drive_speed=-75, steering=0)
BACKWARD_SLOW = Action(drive_speed=-10, steering=0)
TURN_RIGHT = Action(drive_speed=0, steering=70)
TURN_LEFT = Action(drive_speed=0, steering=-70)


def turn_right(angle):
    return Action(drive_speed=0, steering=abs(angle))

def turn_left(angle):
    return Action(drive_speed=0, steering=-abs(angle))

def stop():
    return Action(drive_speed=0, steering=0)

#scan to find best direction to go:
def scan():
    m_ang = 105
    i_ang = 15
    angle = i_ang
    dst1=0
    dst2=0
    count = 1

    # Scan right
    while m_ang > angle:
        yield turn_right(i_ang)  #scan right
        if ultrasonic_sensor.distance() > dst1:
            dst1 = ultrasonic_sensor.distance()
        count += 1
        angle = i_ang*count

    # Return to facing forward
    yield turn_left((count-1)*i_ang)
    count = 1  # Reset count for left scan
    angle=i_ang

    # Scan left
    while m_ang > angle:
        yield turn_left(i_ang)
        if ultrasonic_sensor.distance() > dst2:
            dst2 = ultrasonic_sensor.distance()
        count += 1
        angle = i_ang*count

    # Return to center
    yield turn_right((count-1)*i_ang) 

    print(dst1)
    print(dst2)

    return dst1, dst2

def update_action():
    # action_timer.reset()

    # yield FORWARD_SLOW
    # while action_timer.time() < 1000:
    #     yield

    # yield STOP
    # action = STOP
    # yield action
    # Keep moving forward indefinitely until a stop condition is met
    while True:
        yield FORWARD_FAST  # Move forward indefinitely
        action_timer.reset()
        while action_timer.time() < 100:  # Optional: Small delay to avoid overloading the system
            yield

    # Start checking sensors on arms. When specific conditions are sensed,
    # different actions will be performed.
    # while True:
         # If the ultrasonic sensor detects an obstacle
        if ultrasonic_sensor.distance() < DISTANCE:
            # Back up slowly and wiggle arms if needed
            while action_timer.time() < 1000:
                yield stop()
            action_timer.reset()
            while action_timer.time() < 2000:
                yield
            # Randomly turn left or right for 4 seconds while still backing
            # up slowly.
            # turn = urandom.choice([TURN_LEFT, TURN_RIGHT])
            # yield Action(drive_speed=BACKWARD_SLOW.drive_speed,
            #              steering=turn.steering)
            # action_timer.reset()
            # while action_timer.time() < 4000:
            #     yield
            dst1, dst2 = yield from scan()

            if dst1 > dst2:
                print("Blockage on left, going right")
                yield turn_right(100)  # Use your existing right turn action
            else:
                print("Blockage on right, going left")
                yield turn_left(100)  # Use your existing left turn action
            
            yield FORWARD_FAST  # Resume forward movement


            # Beep and then restore the previous action from before the
            # ultrasonic sensor detected an obstruction.
            action_timer.reset()
            while action_timer.time() < 100:
                yield action

            yield action

        # This adds a small delay since we don't need to read these sensors
        # continuously. Reading once every 100 milliseconds is fast enough.
        action_timer.reset()
        while action_timer.time() < 100:
            yield


# If we fall over in the middle of an action, the arm motors could be moving or
# the speaker could be beeping, so we need to stop both of those.
def stop_action():
    ev3.speaker.beep(0, -1)


while True:

    # ev3.screen.load_image(ImageFile.SLEEPING)
    # ev3.light.off()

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

    # Since update_action() is a generator (it uses "yield" instead of
    # "return") this doesn't actually run update_action() right now but
    # rather prepares it for use later.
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

    # Awake eyes and green light let us know that the robot is ready to go!
    # ev3.speaker.play_file(SoundFile.SPEED_UP)
    # ev3.screen.load_image(ImageFile.AWAKE)
    # ev3.light.on(Color.GREEN)

    # Main control loop for balancing the robot.
    while True:
        # This timer measures how long a single loop takes. This will be used
        # to help keep the loop time consistent, even when different actions
        # are happening.
        single_loop_timer.reset()

        # This calculates the average control loop period. This is used in the
        # control feedback calculation instead of the single loop time to
        # filter out random fluctuations.
        if control_loop_count == 0:
            # The first time through the loop, we need to assign a value to
            # avoid dividing by zero later.
            average_control_loop_period = TARGET_LOOP_PERIOD / 1000
            control_loop_timer.reset()
        else:
            average_control_loop_period = (control_loop_timer.time() / 1000 /
                                           control_loop_count)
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
        if output_power < -100:
            output_power = -100

        # Drive the motors.
        left_motor.dc(output_power - 0.1 * steering)
        right_motor.dc(output_power + 0.1 * steering)

        # Check if robot fell down. If the output speed is +/-100% for more
        # than one second, we know that we are no longer balancing properly.
        if abs(output_power) < 100:
            fall_timer.reset()
        elif fall_timer.time() > 1000:
            break

        # This runs update_action() until the next "yield" statement.
        action = next(action_task)
        if action is not None:
            drive_speed, steering = action

        # Make sure loop time is at least TARGET_LOOP_PERIOD. The output power
        # calculation above depends on having a certain amount of time in each
        # loop.
        wait(TARGET_LOOP_PERIOD - single_loop_timer.time())

    # Handle falling over. If we get to this point in the program, it means
    # that the robot fell over.

    # Stop all of the motors.
    stop_action()
    left_motor.stop()
    right_motor.stop()

    # Knocked out eyes and red light let us know that the robot lost its
    # balance.
    # ev3.light.on(Color.RED)
    # ev3.screen.load_image(ImageFile.KNOCKED_OUT)
    # ev3.speaker.play_file(SoundFile.SPEED_DOWN)

    # Wait for a few seconds before trying to balance again.
    wait(3000)