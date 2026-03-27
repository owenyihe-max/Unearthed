# Jan.17 -- Final version -- Good Luck!

from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop, Icon
from pybricks.robotics import DriveBase
from pybricks.tools import wait, Matrix

hub = PrimeHub()
hub.system.set_stop_button((Button.BLUETOOTH))

# Robot configuration
motorattachmentleft = Motor(Port.C)
motorattachmentright = Motor(Port.D)
motorattachmentleft.control.limits(1110, 20000, 200) # speed, acceleration, torque
motorattachmentright.control.limits(1110, 20000, 200)

motordriveleft = Motor(Port.A, Direction.COUNTERCLOCKWISE)
motordriveright = Motor(Port.B)
drive = DriveBase(motordriveleft, motordriveright, wheel_diameter = 56, axle_track = 144)
drive.use_gyro(True)
print(drive.settings(), drive.heading_control.pid())
drive.settings(500, 200, 300, 250) # straight_speed, straight_acceleration, turn_rate, turn_acceleration
drive.heading_control.pid(19500, 3500, 300, 2, 7) # kp, ki, kd, integral_deadzone, integral_rate

# Wait for IMU to calibrate
hub.light.on(Color.RED)
while not hub.imu.ready(): pass
hub.light.on(Color.MAGENTA)

# ================================ Helper functions ================================

def stopmotors() -> None:
    """Stops all motors to coast.

    """

    motorattachmentleft.stop()
    motorattachmentright.stop()
    drive.stop()

def turnto(angle: Number, radius: Number = 0, then: Stop = Stop.HOLD) -> None:
    """Turns to the specified absolute angle.

    Arguments:
        angle (Number, deg): The target angle
        radius (Number, mm): The radius of the curve
        then (Stop): What to do after finishing the movement

    """

    angletoturn: Number = angle - hub.imu.heading()
    if radius == 0: drive.turn(angletoturn, then = then)
    else: drive.curve(radius, -angletoturn if radius < 0 else angletoturn, then = then)

def initrun(angle: Number) -> None:
    """Starts the run by ramming backward into the wall.

    Arguments:
        angle (Number, deg): The angle the robot is initially facing

    """

    hub.system.set_stop_button((Button.CENTER))

    # Drive backwards a bit, unregulated
    motordriveleft.dc(-50)
    motordriveright.dc(-50)
    wait(300)
    drive.brake()

    # Reset angles
    motordriveleft.reset_angle(0)
    motordriveright.reset_angle(0)
    drive.reset()
    hub.imu.reset_heading(angle)
    motorattachmentleft.reset_angle(0)
    motorattachmentright.reset_angle(0)

def rail_on_wall(distance_mm=800, speed_mm_s=200, wall_side='right', push_turn_deg_s=5):
    drive.reset()

    sign = 1 if wall_side == 'right' else -1
    turn_rate = sign * push_turn_deg_s

    while drive.distance() < distance_mm:
        drive.drive(speed_mm_s, turn_rate)
        wait(5)

    drive.stop()


def initrun_wo_backwards(angle: Number) -> None:
    """This function does NOT backward against the wall!

    Arguments:
        angle (Number, deg): The angle the robot is initially facing

    """

    hub.system.set_stop_button((Button.CENTER))

    # Reset angles
    motordriveleft.reset_angle(0)
    motordriveright.reset_angle(0)
    drive.reset()
    hub.imu.reset_heading(angle)
    motorattachmentleft.reset_angle(0)
    motorattachmentright.reset_angle(0)



def catcherr(err: BaseException) -> bool:
    stopmotors()

    print(repr(err))

    if isinstance(err, SystemExit) and not any(hub.buttons.pressed()):
        # If a SystemExit is triggered but no button was pressed on the hub,
        # it means you clicked the abort button in the IDE

        hub.speaker.beep(50, 50)
        return True

    hub.light.on(Color.RED)
    hub.speaker.beep(100, 50)
    return False

def batterypercent() -> Number:
    v = hub.battery.voltage() / 1000.0
    c = -59 * v ** 2 + 1015.9 * v - 4271
    return round(c)

def batteryinfo() -> None:
    hub.system.set_stop_button((Button.CENTER))
    hub.display.text("%{}".format(batterypercent()))

# ================================ Run code ================================

'''
def run0() -> None:
    global runindex


    drive.straight(450)
    motorattachmentleft.run_angle(500,400)
    drive.straight(-325)
    drive.turn(45)

    runindex += 1
'''


# Mission: careful recovery
def run1() -> None:
    global runindex

    initrun(0)

    #motorattachmentright.run_until_stalled(-1500, duty_limit=30)
    #motorattachmentleft.run_until_stalled(1500, duty_limit=30)
    #run 2 
    drive.settings(400, 500, 300, 300)
    drive.straight(720)
    drive.arc(192, 90)
    #move back
    drive.straight(-150)
    drive.settings(300, 500, 300, 250) 

    # drop right arm    
    #motorattachmentright.run_until_stalled(1000, duty_limit=25)
    motorattachmentright.run_angle(1000,360)
    
    #motorattachmentright.run_angle(500, 130)
    motorattachmentleft.run_until_stalled(-200, duty_limit=30)
    drive.settings(100,100,100,100)
    drive.arc(100, -2.5) # drive to touch the wall

    drive.straight(125)
    motorattachmentright.run_angle(-250, 300)
    #motorattachmentleft.run_angle(90, 105) #pick up the arti

    motorattachmentleft.run_angle(90,110)
    drive.straight(-155)# move back
    motorattachmentleft.run_angle(300, 160)

    drive.settings(500, 600, 500, 400) # go home
    drive.curve(150, 120)
    drive.straight(550)

    drive.settings(300, 500, 300, 250) #default Speed
    runindex += 1

#Owen's run 1
# def run1() -> None:
#     global runindex

#     #motorattachmentright.run_angle(400, -400) # drop right attachment
#     #motorattachmentright.run_angle(400, 500) # drop right attachment
   
#     # motorattachmentleft.run_until_stalled(400, duty_limit = 40) # drop fork

#     #motorattachmentleft.run_angle(100, -530) # lift up the flower
#     #motorattachmentright.run_angle(400, 400) # drop right attachment
    
    
#     drive.straight(870)
#     drive.stop
#     motordriveleft.dc(30)            # small power
#     motordriveright.dc(30)
#     wait(300)                        # lightly push into wall
#     motordriveleft.stop()
#     motordriveright.stop()

#     # pivot 90 degree
#     drive.straight(-25)
#     drive.settings(300, 500,50, 50)  # slow turn for good accuracy
#     drive.turn(90)
#     drive.settings(50, 50,50, 50)  # slow drive in for good accuracy
#     drive.straight(-30)

   
#     motorattachmentleft.run_until_stalled(400, duty_limit = 25) # drop fork
#     motorattachmentright.run_angle(400, -300) # drop right attachment
#     #motorattachmentright.run_until_stalled(-400, duty_limit=25) # drop fork
#     drive.straight(90)
#     motorattachmentleft.run_angle(100, -100) # lift up the flower
#     motorattachmentright.run_angle(400, 400) # drop right attachment
#     drive.straight(-90)

#     # default drive setting:
#     drive.settings(300, 500, 300, 250)
    

#     runindex += 1

# Mission: Surface brushing & Map reveal
def run2() -> None:
    global runindex
    
    initrun(0)
    drive.settings(300, 500, 300, 250)    # default speed

    # <<<< Your code for run 1 goes here <<<<

#going to mission 2
    drive.straight(320)
    turnto(20)
    drive.straight(350)
    turnto(-45)

#doing mission 2
    drive.settings(150, 500, 300, 250)
    drive.use_gyro(False)
    drive.straight(190)    
    drive.use_gyro(True)
    drive.straight(-30)
    motorattachmentright.run_target(500,250)
    drive.settings(300, 500, 300, 250)
#going to mission 
    drive.straight(-140)
    motordriveleft.run_angle(300,-180)
    turnto(-90)
    motorattachmentright.run_target(400,0)
    drive.straight(145)            
    motorattachmentright.run_target(700,250)
    wait(250)
    drive.settings(300, 500, 300, 250)    
    
#going home
    turnto(-150)
    drive.straight(450)
    runindex += 1



# Mission: Angler artifact & Salvage Operation
def run3() -> None: # this is the new run 3. 
    
    global runindex
 
    initrun_wo_backwards(0)
    drive.settings(300, 500, 300, 250)    # default speed


    rail_on_wall(distance_mm = 330, speed_mm_s=250, wall_side='right', push_turn_deg_s=1)
    wait(100)
    drive.settings(100, 300, 300, 250)

    #push the boat up
    drive.stop
    motordriveleft.dc(60)            # medium power
    motordriveright.dc(60)
    wait(800)                        #  push forward till the ship is raised
    motordriveleft.stop()
    motordriveright.stop()

    # back a little bit to not hit the latch
    wait(100)
    drive.straight(-30)

    # turn right a little bit
    drive.stop
    motordriveleft.dc(50)  
    wait(200)                       
    motordriveleft.stop()

    # lower the arm
    motorattachmentleft.run_angle(800,900)

    # push forward to couple the gears
    drive.stop
    motordriveleft.dc(30)            # small power
    motordriveright.dc(30)
    wait(1000)                        # lightly push forward to couple gears
    motordriveleft.stop()
    motordriveright.stop()

    # raise up the angler artifact
    motorattachmentright.run_angle(5000,6500)

    # raise the arm
    drive.straight(-20)
    motorattachmentleft.run_angle(800,-900)
    wait(100)
    
    
    # pull back the lever
    #drive.straight(-200)
    drive.stop
    motordriveleft.dc(-50)            # medium power
    motordriveright.dc(-100)
    wait(800)                        #  push forward till the ship is raised
    motordriveleft.stop()
    motordriveright.stop()


    runindex += 1
    drive.settings(300, 500, 300, 250)    # default speed
    



    # Below is the old attachment used during reginal competition
    '''
    global runindex

    # <<<< Your code for run 3 goes here <<<<
    #drive.settings(300, 500, 300, 250) # straight_speed, straight_acceleration, turn_rate, turn_accel
    drive.settings(350,400,350,200)
    motorattachmentleft.run_until_stalled(-1500, duty_limit=30)
    motorattachmentleft.run_angle(500,120)#lift up the bar
    drive.straight(315)

    motorattachmentleft.run_angle(1500,-90)#grab bar
 
    drive.straight(-115)#grab and pull back
    drive.straight(30)# move forward
    motorattachmentleft.run_angle(1500, 300) # release the bar
# push the red bar
    drive.turn(-50)
    drive.straight(188)
    drive.turn(50)
    drive.straight(166)

    drive.turn(-45) # after pusing the bar, move left
    drive.straight(190)
    drive.turn(45)

    drive.straight(172)# move torward the next mission
    #drive.settings(300,200,150,100)
    drive.turn(90)
    drive.straight(110)

    drive.curve(radius=2, angle=-13)  # turns while moving forward
    motorattachmentright.run_angle(2500,-3000) # move the arti up
    drive.turn(15)

    drive.settings(700,700,500,500) # go fast
    drive.straight(-140)
    drive.turn(-75)
    drive.straight(780)

    runindex += 1
    drive.settings(500, 300, 300, 250)    # default speed
    '''



# def run3() -> None: # this is the old Run 3, run time banchmark 31s. 
#     global runindex

#     # <<<< Your code for run 3 goes here <<<<
#     #drive.settings(300, 500, 300, 250) # straight_speed, straight_acceleration, turn_rate, turn_accel
#     drive.settings(300,350,300,200)
#     motorattachmentleft.run_until_stalled(-500, duty_limit=30)
#     motorattachmentleft.run_angle(500,120)#lift up the bar
#     drive.straight(315)

#     motorattachmentleft.run_angle(1500,-90)#grab bar
 
#     drive.straight(-115)#grab and pull back
#     drive.straight(30)
#     motorattachmentleft.run_angle(1500,200)
   
#     drive.straight(-150) # pre allocate room for the robot to move
#     drive.turn(-45)
#     drive.straight(165)
#     drive.turn(45)

#     motorattachmentleft.run_until_stalled(-500, duty_limit=30)
#     drive.straight(190)#  pusing the red bar
#     drive.turn(-45) # after pusing the bar, move left
#     motorattachmentleft.run_angle(1500,360)# arm up after push
#     drive.straight(190)
    
#     drive.turn(45)

#     drive.straight(292)# move torward the next mission
#     drive.settings(300,200,150,100)
#     drive.turn(90)
#     drive.straight(80)

#     drive.curve(radius=2, angle=-13)  # turns while moving forward
#     motorattachmentright.run_angle(4500,-3500) # move the arti up
#     drive.turn(15)

#     drive.settings(500,500,300,300)
#     drive.straight(-140)
#     drive.turn(-75)
#     drive.straight(780)

#     runindex += 1
#     drive.settings(500, 300, 300, 250)    # default speed


# This is the new added run, and will be run4 (after the ship run)
# This run pushes the left side artifacts into the forum
# Also this run pushes the sitemark to its position
# Afterwards, the robot runs to the right launch area
def run4() -> None:
    global runindex
  
    initrun(0)
    drive.settings(600, 600, 500, 500)
    motorattachmentleft.run_until_stalled(-500,duty_limit=30)
    #wait(200)
    drive.straight(440)
    #wait(200)
    drive.straight(-250)
    #wait(200)
    motorattachmentleft.run_until_stalled(500,duty_limit=30)
    drive.straight(150)
    drive.turn(52)
    drive.settings(800, 800, 500, 500)
    #drive.straight(1400)
    drive.arc(5000,15)
    drive.settings(400, 500, 300, 300)

    drive.settings(300, 500, 300, 250)
    runindex += 1

# Mission: who lived here & Forge
def run5() -> None:
    global runindex

    drive.settings(300, 500, 300, 250)    # default speed
    initrun(-35)

    # <<<< Your code for run 4 goes here <<<<

#    drive.straight(720)
#    drive.turn(-22)
#    drive.straight(-115)
#    drive.turn(50)
#    drive.straight(70)
#    drive.turn(-135)
#    drive.straight(-420)
#    motorattachmentright.run_angle(350,125)
#    drive.turn(110)

    drive.straight(650)
    turnto(40)
    drive.straight(90)
    motorattachmentright.run_angle(500,800)
    drive.straight(30)
    motorattachmentright.run_angle(500,20)
    drive.straight(30)
    motorattachmentright.run_angle(500,-360)
    drive.straight(-75)
    motordriveright.run_angle(400,-100)
    drive.straight(-5)
    motordriveright.run_angle(500,280)
    drive.straight(-100)

    drive.settings(500, 700, 500, 500)    # fast speed

    drive.arc(750,-50)

    runindex += 1
    drive.settings(300, 500, 300, 250)    # default speed

# mission: what's on sale; tip the scales
def run6() -> None:
    global runindex

    drive.settings(300, 500, 300, 250)    # default speed
    # initrun(0)


    drive.straight(330)
    drive.stop
    motordriveleft.dc(40)            # small power
    motordriveright.dc(40)
    wait(400)                        # lightly push into wall
    motordriveleft.stop()
    motordriveright.stop()

    motorattachmentleft.run_angle(600, -330)    # grasp the drawer
    #wait(500)
    #motorattachmentright.run_angle(600, 300)    # hit the bucket
    motorattachmentright.run_until_stalled(1500, duty_limit=60)
    drive.straight(-10)
    drive.turn(-5)                             # turn a little bit as it helps to pull the drawer
    #motorattachmentleft.run_angle(300, 240)     # pull the drawer
    motorattachmentleft.run_angle(600, 350)     # pull the drawer
    wait(100)

    drive.straight(-180)                        # restore the building
    wait(100)
    drive.straight(20)  
    motorattachmentright.run_angle(300, -290)   # raise the hook

    drive.settings(100, 100, 100, 100)          # slow turn to raise the table and release hook
    drive.arc(-100,33)                          # arc to hit the red bar

    drive.settings(600, 600, 300, 250)    # max speed back to base
    #drive.straight(-300)  
    drive.arc(-550,-60)
    
    #drive.arc(-200, 20)         # left forward
    #drive.arc(-200, -75)

    runindex += 1



# mission: Silo
def run7() -> None:
    global runindex

    initrun(0)

    drive.settings(300, 500, 300, 250)    # default speed

    # <<<< Your code for run 5 goes here <<<<

    motorattachmentright.run_angle(200,-170)
    drive.straight(345)

    def knzovk():
        motorattachmentright.run_angle(3000,130)
        motorattachmentright.run_angle(3000,-200)
    for _ in range(3):
        knzovk()

    drive.straight(-300)
    runindex += 1
   # drive.turn(-15)
  #  drive.straight(530)


  #  drive.turn(-45)
    
   # drive.straight(200)

   # drive.turn(-70)
   # drive.straight(135)
   # drive.turn(-15)
    
   # motorattachmentright.run_angle(3000,130)
   # motorattachmentright.run_angle(3000,-200)


   # drive.turn(60)
  #  drive.straight(-200)
   # drive.turn(60)
  #  drive.settings(500, 500, 300, 250) # straight_speed, straight_acceleration, turn_rate, turn_acceleration
   # drive.straight(-800)
  #  drive.turn(25)
   # drive.settings(300, 500, 300, 250) # straight_speed, straight_acceleration, turn_rate, turn_acceleration


   # runindex += 1




# This is the last run. it restores the statue and drops two artifacts.
def run8() -> None:

    global runindex

    # drive.settings(300, 500, 300, 250)    # default speed
    
    # new last run. use a hook to dump 2 artifacts:
    initrun_wo_backwards(0)
    #drive.settings(500, 500, 200, 200)
    drive.settings(300, 500, 200, 200)
    drive.straight(880)
    wait(100)
    drive.turn(38)
    wait(100)


    # let the statue block the robot for good alighnment
    drive.straight(100)
    drive.stop
    motordriveleft.dc(30)            # small power
    motordriveright.dc(30)
    wait(1500)                        # lightly push into wall
    motordriveleft.stop()
    motordriveright.stop()
    
    # increase turn rate to ensure the statue can stand up
    #drive.settings(500, 300, 600, 600)
    drive.settings(500, 300, 300, 300)

    # turn left a little bit for better robutness
    drive.turn(-10)

    # use a differnt method to turn so that even it stuck it can quit:
    drive.stop()
    motordriveleft.dc(60)
    motordriveright.dc(-60)
    wait(300)
    motordriveleft.stop()
    motordriveright.stop()

    # drop artifacts:
    motorattachmentleft.run_angle(500,300)

    # back
    drive.straight(-150)

    drive.settings(300, 500, 300, 250)
    runindex += 1


    # Below are the codes used in reginal
    '''
    global runindex
    drive.settings(300, 500, 300, 250)    # default speed

    
    # Last run code below:
    # lift up the basket a little bit to prevent artifact dropping
    motorattachmentleft.run_angle(300,50)

    drive.settings(600, 400, 300, 300)  
    drive.straight(180)
    #wait(2000)
    #drive.turn(-45)
    #wait(2000)
    drive.straight(640)
    #wait(2000)

    drive.turn(20)
    #drive.straight(175)
    
    # let the statue block the robot for good alighnment
    drive.stop
    motordriveleft.dc(30)            # small power
    motordriveright.dc(30)
    wait(1500)                        # lightly push into wall
    motordriveleft.stop()
    motordriveright.stop()


    #wait(2000)
    # increase turn rate to ensure the statue can stand up
    drive.settings(500, 300, 600, 600)

    # use a differnt method to turn so that even it stuck it can quit:
    drive.stop()
    motordriveleft.dc(100)
    motordriveright.dc(-100)
    wait(350)
    motordriveleft.stop()
    motordriveright.stop()

    #drive.turn(20, wait=False)    # stand up the statue
    ## Loop while the movement is not yet finished
    #while not drive.done():
    #    if drive.stalled():
    #        wait(5)
    #        drive.stop()
    #        break 
    

    drive.turn(-10)
    #drive.straight(35)

    #wait(2000)
    drive.straight(50)

    drive.arc(50, 25) # adjust the angle for better dump

     # dump artifact
    motorattachmentleft.run_angle(300,-250)
    #wait(2000)
    wait(500)
    motorattachmentleft.run_angle(300,250)
    #wait(2000)

    # back fast
    drive.settings(600, 600, 600, 600)
    drive.straight(-230)
    
    drive.settings(300, 500, 300, 250)
    runindex += 1
    '''


def run9() -> None:
    global runindex

    initrun(0)

    motorattachmentright.run_until_stalled(-1500, duty_limit=30)
    motorattachmentleft.run_until_stalled(1500, duty_limit=30)
    #run 2 
    drive.settings(400, 500, 300, 300)
    drive.straight(720)
    drive.arc(192, 90)
    #move back
    drive.straight(-150)
    drive.settings(300, 500, 300, 250) #default speed
    
    motorattachmentright.run_until_stalled(1000, duty_limit=30)
    motorattachmentleft.run_until_stalled(-1000, duty_limit=30)
    drive.settings(100,100,100,100)
    drive.arc(20, -1.5) # drive to touch the wall

    drive.straight(130)
    motorattachmentright.run_angle(-300, 300)
    motorattachmentleft.run_angle(400, 100) #pick up the arti
    drive.straight(-155)# move back
    motorattachmentleft.run_angle(300, 160)

    drive.settings(500, 600, 500, 400) # go home
    drive.curve(150, 120)
    drive.straight(550)

    runindex += 1
    drive.settings(300, 500, 300, 250)    # default speed

# def run8() -> None:
#     global runindex

#     initrun(0)
#     #run 2 
#     drive.straight(720)
#     drive.arc(200, 90)
#     drive.settings(300,300,300,300)
#     #paralel parking
#     drive.arc(-270, -20)
#     drive.arc(100, -20)
#     drive.straight(-40)
    
#     motorattachmentright.run_until_stalled(500, duty_limit=30)
#     motorattachmentleft.run_until_stalled(-300, duty_limit=30)
#     drive.settings(100,100,100,100)
#     drive.arc(20, -2) # drive to touch the wall

#     drive.straight(130)
#     motorattachmentright.run_angle(-300, 300)
#     motorattachmentleft.run_angle(300, 142)
#     drive.straight(-150)# move back
#     motorattachmentleft.run_angle(300, 160)

#     drive.settings(400, 500, 400, 300) # go home
#     drive.curve(150, 120)
#     drive.straight(550)

#     runindex += 1
#     drive.settings(300, 500, 300, 250)    # default speed


# ================================ Image bitmaps ================================

digits = [
    Matrix([[0,1,1,1,0],
            [0,1,0,1,0],
            [0,1,0,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,0,1,0,0],
            [0,1,1,0,0],
            [0,0,1,0,0],
            [0,0,1,0,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,0,0,1,0],
            [0,1,1,1,0],
            [0,1,0,0,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,0,0,1,0],
            [0,1,1,1,0],
            [0,0,0,1,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,0,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0],
            [0,0,0,1,0],
            [0,0,0,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,1,0,0,0],
            [0,1,1,1,0],
            [0,0,0,1,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,1,0,0,0],
            [0,1,1,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,0,0,1,0],
            [0,0,1,0,0],
            [0,1,0,0,0],
            [0,1,0,0,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0]]) * 100,

    Matrix([[0,1,1,1,0],
            [0,1,0,1,0],
            [0,1,1,1,0],
            [0,0,0,1,0],
            [0,1,1,1,0]]) * 100,
]

icons = {
   "battery":  Matrix([[1,1,1,1,0],
                       [1,0,0,1,1],
                       [1,1,1,1,0],
                       [0,0,0,0,0],
                       [0,0,0,0,0]]) * 100,
}

# ================================ Master program ================================

# You can add more runs by adding another entry in the list below
runindex: int = 0
runs = [ # [Icon, Callback]
    #[digits[0], run0],
    [digits[1], run1],
    [digits[2], run2],
    [digits[3], run3],
    [digits[4], run4],
    [digits[5], run5],
    [digits[6], run6],
    [digits[7], run7],
    [digits[8], run8],
    # More runs here ...
    [icons["battery"], batteryinfo]
]
numruns: int = len(runs)

# Program is ready
hub.speaker.beep(900, 100)

while True:
    stopmotors()

    # Show selection
    hub.light.on(Color.GREEN)
    hub.display.icon(runs[runindex][0])

    # Wait for button press
    buttons = set()
    while not any(buttons): buttons = hub.buttons.pressed()

    if Button.CENTER in buttons:
        # "Run selected" pressed

        hub.speaker.beep(1100, 50)

        # Wait for button released
        while any(hub.buttons.pressed()): pass
        hub.light.on(Color.WHITE)
        hub.display.off()

        try:
            # Do selected run
            runs[runindex][1]()
            stopmotors()
            hub.speaker.beep(800, 100)
            hub.speaker.beep(2000, 100)

        except BaseException as err:
            # An error happened
            if catcherr(err): raise # It was the abort button in the IDE, so end the program

        runindex %= numruns
        hub.system.set_stop_button((Button.BLUETOOTH))
        while Button.CENTER in hub.buttons.pressed(): pass

    elif Button.RIGHT in buttons:
        # "Next" pressed
        runindex = (runindex + 1) % numruns
        wait(200)
        hub.speaker.beep(600, 50)

    elif Button.LEFT in buttons:
        # "Previous" pressed
        runindex = (runindex + numruns - 1) % numruns
        wait(200)
        hub.speaker.beep(550, 50)

