#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                                 InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile


# # This program requires LEGO EV3 MicroPython v2.0 or higher.
# # Click "Open user guide" on the EV3 extension tab for more information.


# # Create your objects here.
ev3 = EV3Brick()

left_motor = Motor(Port.B)
right_motor = Motor(Port.C)
lift_motor = Motor(Port.D)
steer_pair = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=114)

lift_motor.run_time(100, 1000, then=Stop.HOLD, wait=True)



# # # Write your program here.
# # # Initialize a motor at port B.
# # test_motor = Motor(Port.B)
# # # Play a sound.
# # ev3.speaker.beep()
# # # Run the motor up to 500 degrees per second. To a target angle of 90 degrees.
# # test_motor.run_target(500, 90)
# # # Play another beep sound.
# #ev3.speaker.beep(1000, 500)

# #ev3.speaker.set_speech_options(language='es', voice='f2', speed=None,
# #pitch=None)
# #ev3.speaker.say("me gusta los huevous")
# color = ColorSensor(Port.S1)
# while True:
#     print(color.color())
# def is_dark():
#     return color.reflection() < 11

# while True:
#     reflection_value = color.reflection()  # Get reflection value (0 to 100)
#     #print("Reflective Value:", reflection_value)  # Print to console

#     if is_dark():
#         print(reflection_value)

#     wait(500)
    # if color.color()==Color.BLUE:
    #     print("Color blue detected")

    # reflection_value = color.reflection()

    # if reflection_value < 30:  # you can adjust this threshold based on your surface
    #     print("Low reflection detected - likely the blue tape")


# from pybricks.hubs import EV3Brick
# from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
#                                InfraredSensor, UltrasonicSensor, GyroSensor)
# from pybricks.parameters import Port, Stop, Direction, Button, Color
# from pybricks.tools import wait, StopWatch, DataLog
# from pybricks.robotics import DriveBase
# from pybricks.media.ev3dev import SoundFile, ImageFile


# # This program requires LEGO EV3 MicroPython v2.0 or higher.
# # Click "Open user guide" on the EV3 extension tab for more information.




# # Create your objects here.
# ev3 = EV3Brick()
# left_motor = Motor(Port.B)
# right_motor = Motor(Port.C)




# color = ColorSensor(Port.S1)
# ultra = UltrasonicSensor(Port.S4)




# steer_pair = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=114)


# tape_position="right"
# angle = 0
# avoid = None
# ding = 0


# # Write your program here.
# #Move forward
# def forward(speed=1000):
#   steer_pair.drive(speed, 0)




# def forward_w_time(speed, duration_ms):
#   steer_pair.drive(speed, 0)
#   wait(duration_ms)
#   steer_pair.drive(0, 0)




# #back
# def backwards(duration_time):
#   steer_pair.drive(-50,0)
#   wait(duration_time)
#   steer_pair.drive(0,0)


# # def check(angle,tape_pos):
 




# def right_avoid():
#    global avoid
#    avoid = "right"
#    print("right avoid")
#    global angle
#    print("Object detected, avoid go right.")


#    steer_pair.drive(0,0)
#    backwards(2000)


#    steer_pair.turn(90)
#    angle = angle +1
  


#    forward_w_time(1000,2000)
#    if color.color()==Color.BLACK:
#       tape_position = "right"


#    if (angle%4==1) and (ultra.distance()<150 or color.color()==Color.BLACK):
#        steer_pair.turn(-90) #facing forward
#        angle = angle +3
#        if ultra.distance()<150:
#            left_avoid()
     
     
#    forward_w_time(1000,2000)
#    steer_pair(-90)
#    angle = angle +3




# def left_avoid():
#    global avoid
#    avoid = "left"
#    print("left avoid")
#    global angle
#    print("Object detected, avoid go left.")


#    steer_pair.drive(0,0)
#    backwards(2000)


#    steer_pair.turn(-90)
#    angle = angle +3
  


#    if color.color()==Color.BLACK:
#       tape_position = "left"


#    if (angle%4==3) and (ultra.distance()<150 or color.color()==Color.BLACK):
#        steer_pair.turn(90) #facing forward
#        angle = angle +1
#        if ultra.distance()<150:
#            right_avoid()
     
     
#    forward_w_time(100,2000)
#    steer_pair.turn(90)
#    angle = angle +1






# #turn around
# def turn_around():
#   steer_pair.turn(180)


# def where_tape():
#    global tape_position


#    print("Color blue detected")
#    steer_pair.drive(0,0)
#    steer_pair.turn(15)
#    wait(300)


#    if color.color()==Color.BLACK:
#        print("tape on right")
#        tape_position="right"
#        steer_pair.turn(-30)
#        print("turned -30")
#    else:
#        print("tape on left")
#        tape_position="left"
#        steer_pair.turn(30)
      


     

# while True:
#     if ultra.distance() <150:
#         if tape_position=="left":
#             right_avoid()
#         if tape_position=="right":
#             left_avoid()
#     else:
#         forward(1000)




#     #Turned to black because robot detects blue tape as black
#     if color.color()==Color.BLACK:
#         if angle%4==1:
#             tape_position="right"
#             steer_pair.turn(-90)
#             angle = angle+3
#         if angle%4==3:
#             tape_position="left"
#             steer_pair.turn(-90)
#             angle = angle+1
#             #steer_pair.drive(0,0)
        
#         forward(1000)




#     wait(100)




