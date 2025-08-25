#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                               InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile

# Create your objects here.
ev3 = EV3Brick()

#Initilize motors
right_motor = Motor(Port.A)
left_motor = Motor(Port.D)

#Initilize sensors
gyro = GyroSensor(Port.S2)
ultra = UltrasonicSensor(Port.S4)

# Constants
TARGET_LOOP_PERIOD = 15  # ms
GYRO_CALIBRATION_LOOP_COUNT = 200
CALIBRATE_INTERVAL = 500  # perform calibrate after so many ms
SET_POINT = 0
ACCEPTABLE_SET_POINT = 3
MAX_BALANCING_LOOP = 500
#PID factors
KP=10.0
KI = 1.0
KD=0.1

# Initialize timers
calibrate_timer = StopWatch()

prev_Error = 0
integral = 0
offset = 0

# tilt info
ti_timer = StopWatch()
ti_angle = SET_POINT
ti_speed = 0
ti_prev_time = 0
ti_delta_time = 0

# Calibrate gyro offset
def calibrate(force_it = False):
    global offset
    if force_it or calibrate_timer.time() > CALIBRATE_INTERVAL:
        gyro_sum = 0
        for _ in range(GYRO_CALIBRATION_LOOP_COUNT):
            gyro_sum += gyro.speed()
            wait(5)

        offset = gyro_sum / GYRO_CALIBRATION_LOOP_COUNT
        calibrate_timer.reset()
    return

# update Angle
def upd_tilt_info(reset_only = False):
    global ti_timer
    global ti_angle
    global ti_speed
    global ti_prev_time
    global ti_delta_time

    if (reset_only):
        ti_timer.reset()
    else:
        ti_speed = gyro.speed()
        ti_speed -= offset
        cur_time = ti_timer.time()
        print("curr time: " + str(cur_time))
        print("prev time: " + str(ti_prev_time))
        ti_delta_time=cur_time-ti_prev_time
        ti_angle += (ti_speed * (ti_delta_time))
        ti_prev_time = cur_time 
    return 

# traverse the obstacle course
def traverse():
    left_motor.run(50)
    right_motor.run(50)
    return 

def balance():
    global prev_Error
    global integral

    loop_count = 0
    upd_tilt_info()
    error = SET_POINT - ti_angle
    # while error > ACCEPTABLE_SET_POINT and 
    while loop_count < MAX_BALANCING_LOOP:
        integral += error * ti_delta_time
        derivative = (error - prev_Error) / ti_delta_time
        output_power = KP * error + KI * integral + KD * derivative
        left_motor.dc(output_power)
        right_motor.dc(output_power)

        prev_Error = error

        loop_count += 1

        upd_tilt_info()
        error = SET_POINT - ti_angle

    prev_Error = error
    return

# do the initial calibration and set the starting point of the update current angle
calibrate(True)
upd_tilt_info(True)

# Main control loop for balancing
while True:
    calibrate()
    traverse()
    balance()
    upd_tilt_info()
