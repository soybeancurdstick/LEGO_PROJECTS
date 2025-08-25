#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                               InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile








# This program requires LEGO EV3 MicroPython v2.0 or higher.
# Click "Open user guide" on the EV3 extension tab for more information.



# Create your objects here.
ev3 = EV3Brick()


#Initilize motors
right_motor = Motor(Port.A)
left_motor = Motor(Port.D)
#arm_motor = Motor(Port.C)

#Initilize sensors
#touchArm=TouchSensor(Port.S1)
gyro = GyroSensor(Port.S2)
gyro.reset_angle(0)
#touch=TouchSensor(Port.S3)
ultra = UltrasonicSensor(Port.S4)


# Write your program here.
# Constants
TARGET_LOOP_PERIOD = 3  # ms
GYRO_CALIBRATION_LOOP_COUNT = 300
GYRO_OFFSET_FACTOR = 0.005

#PD values initial was 15 and 0.8, 8 and -1.2
Kp=28
Kd=2

# Initialize timers
fall_timer = StopWatch()
control_loop_timer = StopWatch()
robot_body_angle=-0.005
# Calibrate gyro offset
gyro_sum = 0
for _ in range(GYRO_CALIBRATION_LOOP_COUNT):
    gyro_sum += gyro.speed()
    wait(5)
gyro_offset = gyro_sum / GYRO_CALIBRATION_LOOP_COUNT

# Main control loop for balancing
while True:
    control_loop_timer.reset()

    # If the angle is within a tiny range, reset it to zero
    if abs(robot_body_angle) < 0.05:
        robot_body_angle = 0

    # Read gyro value and calculate the body angle
    gyro_sensor_value = gyro.speed()
    gyro_offset *= (1 - GYRO_OFFSET_FACTOR)
    gyro_offset += GYRO_OFFSET_FACTOR * gyro_sensor_value
    robot_body_rate = gyro_sensor_value - gyro_offset
    robot_body_angle += robot_body_rate * (TARGET_LOOP_PERIOD / 1000)

    # Control feedback calculation
    output_power = Kd * robot_body_rate + Kp * robot_body_angle

    # Limit output power to motor speed range
    if output_power > 100:
        output_power = 100
    elif output_power < -100:
        output_power = -100

    if robot_body_angle > 5:  # Forward tilt
        print("Falling forward, correcting...")
    elif robot_body_angle < -5:  # Backward tilt
        print("Falling backward, correcting...")

    print("Angle:", robot_body_angle, "Power:", output_power)


    # Apply control to motors
    left_motor.dc(output_power)
    right_motor.dc(output_power)
    print("Motor Power:", output_power)

    # Reset fall timer when angle returns to safe range after correction
    SAFE_ANGLE = 2  # Angle range where robot is stable
    if abs(robot_body_angle) < SAFE_ANGLE:
        fall_timer.reset()  # Robot is upright, reset timer

    # Stop if the robot remains uncorrected for too long
    elif fall_timer.time() > 1000:  # 1000 ms timeout
        print("Robot has fallen! Stopping...")
        break

    # If the robot falls over, stop and signal
    if abs(output_power) < 100:
        fall_timer.reset()
    elif fall_timer.time() > 1000:
        break

    # Ensure loop time is consistent
    wait(TARGET_LOOP_PERIOD - control_loop_timer.time())

# Stop motors if the robot falls
left_motor.stop()
right_motor.stop()

