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

#constant variables
DISTANCE = 300
SPEED=300

# Move forward
def forward(speed=SPEED):
    steer_pair.drive(speed, 0)

# Go backwards for the given amount of time
def backwards(duration_time):
    steer_pair.drive(-50, 0)
    wait(duration_time)
    steer_pair.drive(0, 0)

# Checks if color is dark (method to find tape)
def is_dark():
    print(color.color())
    if color.color()==Color.BLACK or color.color()==Color.BLUE:
        steer_pair.stop()
        backwards(2000)
        ev3.speaker.set_speech_options(language='en', voice='f2', speed=None,pitch=None)
        ev3.speaker.say("diabetes")
        ev3.speaker.set_volume(200)
        ev3.speaker.beep(1000, 500)
        steer_pair.turn(180)
        return True
    else:
        return False
    # return color.reflection() < 11

def scan():
    m_ang = 105
    i_ang = 15
    angle = i_ang
    dst1=0
    dst2=0
    count = 1

    while m_ang > angle:
        steer_pair.turn(i_ang) #scan right
        if ultra.distance() > dst1:
            print(ultra.distance())
            dst1=ultra.distance()
        count+=1
        angle = i_ang*count
    #END OF WHILE
    
    steer_pair.turn((count-1)*i_ang*-1) #return facing forward
    count = 1
    angle = i_ang

    while m_ang > angle:
        steer_pair.turn(-1*i_ang) #scan left
        if ultra.distance() > dst2:
            print(ultra.distance())
            dst2=ultra.distance()
        count+=1
        angle = i_ang*count
    #END OF WHILE

    steer_pair.turn((count-1)*i_ang)



    # steer_pair.turn(120) #scan right
    # dst1=ultra.distance()
    # steer_pair.turn(-240)
    # dst2=ultra.distance() #scan left
    # steer_pair.turn(120) #original position
    print(dst1)
    print(dst2)
    return dst1, dst2


# Main function
def main(): 
    print("Starting main loop...") 
    while True:

        if ultra.distance() < DISTANCE:
            steer_pair.stop()
            dst1, dst2 = scan()
            if dst1 > dst2: #more space right
                print("Blockage on left, going right")
                steer_pair.turn(100) #turn right slightly
            else: #more space left
                 print("Blockage on right, going left")
                 steer_pair.turn(-100) #turn left slightly
        elif is_dark():
            forward(SPEED)
        else:
            forward(SPEED)

        wait(100)

# Call the main function
if __name__ == "__main__":
    angle=0
    print("Calling main function...") 
    main()

