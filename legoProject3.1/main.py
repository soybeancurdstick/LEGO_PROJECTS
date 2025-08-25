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
#touch=TouchSensor(Port.S3)
ultra = UltrasonicSensor(Port.S4)


# Write your program here.

# Initialize timers
fall_timer = StopWatch()
control_loop_timer = StopWatch()
robot_body_angle=-0.05

# CONSTANTS
GYRO_CALIBRATION_LOOP_COUNT = 200
GYRO_OFFSET_FACTOR = 0.0005
TARGET_LOOP_PERIOD = 10  # Faster loop
Kp = 35  # Increased proportional gain
Kd = 0.6  # Adjusted derivative gain

gyro_sum = 0
for _ in range(GYRO_CALIBRATION_LOOP_COUNT):
    gyro_sum += gyro.speed()
    wait(5)
gyro_offset = gyro_sum / GYRO_CALIBRATION_LOOP_COUNT  # Calibrate

while True:
    control_loop_timer.reset()

    # Read and update gyro value
    gyro_sensor_value = gyro.speed()
    gyro_offset = gyro_offset + (gyro_sensor_value - gyro_offset) * 0.1  # Update drift
    robot_body_rate = gyro_sensor_value - gyro_offset
    robot_body_angle += robot_body_rate * (TARGET_LOOP_PERIOD / 1000)

    # Control feedback with tuning adjustments
    output_power = Kd * robot_body_rate + Kp * robot_body_angle

    # Apply control to motors
    if output_power > 100:
        output_power = 100
    elif output_power < -100:
        output_power = -100

    left_motor.dc(output_power)
    right_motor.dc(output_power)

    # Emergency stop if the robot's power is too weak to respond
    if abs(output_power) < 10:
        left_motor.stop()
        right_motor.stop()
        break

    # Ensure consistent loop time
    wait(TARGET_LOOP_PERIOD - control_loop_timer.time())

# Stop the motors after falling
left_motor.stop()
right_motor.stop()