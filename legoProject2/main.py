#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, ColorSensor, UltrasonicSensor)
from pybricks.parameters import Port, Color
from pybricks.robotics import DriveBase
from pybricks.tools import wait

# Create your objects here.
ev3 = EV3Brick()
left_motor = Motor(Port.B)
right_motor = Motor(Port.C)
color = ColorSensor(Port.S1)
ultra = UltrasonicSensor(Port.S4)

steer_pair = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=114)

# Global variables
tape_position = "right"
angle = 0
avoid = None
wall_hit = False
tape_hit = False
just_turned=False

# Move forward
def forward(speed=100):
    steer_pair.drive(speed, 0)

# Go forwards for the given amount of time
def forward_w_time(speed, duration_ms):
    steer_pair.drive(speed, 0) 
    wait(duration_ms) 
    steer_pair.drive(0, 0)

# Go backwards for the given amount of time
def backwards(duration_time):
    steer_pair.drive(-50, 0)
    wait(duration_time)
    steer_pair.drive(0, 0)

# Checks if color is dark (method to find tape)
def is_dark():
    return color.reflection() < 11

# Right Avoidance Function
def right_avoid():
    global avoid, tape_position, tape_hit, wall_hit, angle, just_turned  # Declare global variables
    avoid = "right"
    print("Entering right_avoid with wall_hit={} and tape_hit={} and just_turned={}".format(wall_hit, tape_hit, just_turned))

    
    steer_pair.drive(0, 0)
    backwards(2000)  # Move back for 2 seconds

    if just_turned:
        just_turned=False
    else:
        steer_pair.turn(90)  # Turn right by 90 degrees
        angle += 1
    
        forward_w_time(100, 2000)  # Move forward for 2 seconds

    #if color.color()==Color.BLACK:
    if is_dark():
        tape_position = "right"
        tape_hit = True

    if (angle % 4 == 1) and (ultra.distance() < 150 or is_dark()):
    #if (angle % 4 == 1) and (ultra.distance() < 150 or color.color()==Color.BLACK):
        print("its getting into this")
        steer_pair.turn(-90)  # Turn to face forward
        angle += 3
        if ultra.distance() > 1500:
            print(">1500 Obstacle detected at {} mm".format(ultra.distance()))
            tape_hit = False
            wall_hit = False
        if ultra.distance() < 400:
            print("<150 Obstacle detected at {} mm".format(ultra.distance()))
            wall_hit = True
            just_turned=True
            print("just switched to left avoids")
            left_avoid()

    steer_pair.turn(-90)  # Turn again after avoidance
    angle += 3

# Left Avoidance Function
def left_avoid():
    global avoid, tape_position, tape_hit, wall_hit, angle, just_turned  # Declare global variables
    avoid = "left"
    print("Entering left_avoid with wall_hit={} and tape_hit={} and just_turned={}".format(wall_hit, tape_hit, just_turned))

    
    steer_pair.drive(0, 0)
    backwards(2000)  # Move back for 2 seconds

    if just_turned:
        just_turned=False
    else:
        steer_pair.turn(-90)  # Turn left by 90 degrees
        angle += 3
    
        forward_w_time(100, 2000)  # Move forward for 2 seconds
    
    if is_dark():
    #if color.color() == Color.BLACK:
        tape_position = "left"
        tape_hit = True

    if (angle % 4 == 3) and (ultra.distance() < 150 or is_dark()):
    #if (angle % 4 == 3) and (ultra.distance() < 150 or color.color()==Color.BLACK):
        print("its getting into this")
        steer_pair.turn(90)  # Turn to face forward
        angle += 1
        if ultra.distance() > 1500:
            print(">1500 Obstacle detected at {} mm".format(ultra.distance()))
            tape_hit = False
            wall_hit = False
        if ultra.distance() < 400:
            print("<150 Obstacle detected at {} mm".format(ultra.distance()))
            wall_hit = True
            just_turned=True
            print("just switched to right avoids")
            right_avoid()

    steer_pair.turn(90)  # Turn again after avoidance
    angle += 1

# Turn around 180 degrees
def turn_around():
    steer_pair.turn(180)
    angle = angle +2

# Main function
def main(): 
    global tape_position, angle, wall_hit, tape_hit
    print("Starting main loop...") 
    while True:
        if ultra.distance() < 150:
            if tape_position == "left":
                right_avoid()
            if tape_position == "right":
                left_avoid()
        else:
            forward(100)

        #if color.color()==Color.BLACK:
        if is_dark():
            print(color.color())
            tape_hit=True
            if angle % 4 == 1:
                print("is_dark tape pos right")
                tape_position = "right"
                steer_pair.turn(-90)
                angle += 3
            elif angle % 4 == 3:
                print("is_dark tape pos left")
                tape_position = "left"
                steer_pair.turn(90)
                angle += 1
            else:
                left_avoid()
        else:
            forward(100)

        if wall_hit and tape_hit:
            print("Finished. Turning around.")
            turn_around()
            wall_hit = False
            tape_hit = False

        wait(100)

# Call the main function
if __name__ == "__main__":
    angle=0
    print("Calling main function...") 
    main()

