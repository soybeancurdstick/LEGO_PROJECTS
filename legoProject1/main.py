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

#Function for motor movement
def move_motor(motor, speed, degree):
    motor.run_target(speed, degree, then=Stop.HOLD)  # Corrected syntax
    print("Position of motor after move: ", motor.angle())
    wait(2000)  # Wait for 2 seconds
    motor.reset_angle(0)  # Reset angle


##############LARGE MOTOR MOVEMENT##############
test_motor = Motor(Port.B)

# Move large motor clockwise fast and slow
print("running large CW fast")
move_motor(test_motor, 1000, 360)


print("running L CW slow")
move_motor(test_motor, 300, 360)


#Move large motor CCW fast and slow
print("running L CCW fast")
move_motor(test_motor, 1000, -360)

print("running L CCW slow")
move_motor(test_motor, 300, -360)


###################MEDIUM MOTOR MOVEMENT################

# medium_motor = Motor(Port.A)

# # Move small motor clockwise fast and slow
# print("running medium CW fast")
# move_motor(medium_motor, 1000, 360)


# print("running M CW slow")
# move_motor(medium_motor, 300, 360)



# #Move medium motor CCW fast and slow
# print("running medium CCW fast")
# move_motor(medium_motor, 1000, -360)

# print("running medium CCW slow")
# move_motor(medium_motor, 300, -360)



# print("large motor final position: ", test_motor.angle())
# print("medium motor final position: ", medium_motor.angle())

########SENSORS########

#touch = TouchSensor(Port.S2)
color = ColorSensor(Port.S1)
ultra = UltrasonicSensor(Port.S4)
#gyro = GyroSensor(Port.S1)
#gyro.reset_angle(0)

while True:
    # if touch.pressed():
    #     print("Touch sensor was pressed")
    #     move_motor(test_motor, 1000, 360)
      


    if color.color()==Color.WHITE:
        print("Color white detected")
        move_motor(test_motor, 300, 360)
    

    distance = ultra.distance()
    print("Object is {} cm away".format(distance))
    if distance<=15:
        print("Object is {} cm away".format(distance))
        move_motor(medium_motor, 1000, 360)

    
    # angle = gyro.angle() % 360
    # #print("Normalized angle is {}".format(angle))
    # if angle <= 40:
    #     print("Angle is less than or equal to 40 degrees, running motor")
    #     move_motor(medium_motor, 300, 360)

    wait(200)
    