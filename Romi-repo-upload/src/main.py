# Romi Main
import cotask
from TaskMotor_Audit import taskmotor
from taskuser_lab5 import TaskUser
from TaskLBJ import TaskLine
import Encoder
import MotorDriver
import pyb
from pyb import Timer, Pin, I2C
from array import array
from ClosedLoop import ClosedLoop, Observer
from sensorDriver import lineSensor
from line_calibration import save_calibration, load_calibration
from sensor_bar_graph import plot_adc
from IMUDriver import IMU
import imu_calibrate
from BumpDriver import BumpSensor

sample_time = 10  # ms

Ts = 0.010 #Sample Time

Ao = ([ [0.78812762774531098, -6.3952099406855281, 0.008898639634696939],[0.008898639634696939, 0.35323276172170459, 4.6257135342728616e-05], [0, -211.12868214820364, 1], ])
Bo = ([ [1.3072525368114312, 6.3952099406855281], [0.006795393453919895, 0.64676723827829541], [0, 211.12868214820364],])

def main():

    # -----------------------------------
    # LINE CALIBRATION
    # -----------------------------------
    CALIBRATION_FILE = "line_calibration.json" # file where the calibration lives
    MIN_SPAN = 10

    sensor_pins = (Pin.cpu.A0, Pin.cpu.A1, Pin.cpu.C1, Pin.cpu.A4, Pin.cpu.C5,
                   Pin.cpu.B0, Pin.cpu.A6, Pin.cpu.C3, Pin.cpu.A7, Pin.cpu.C2,
                   Pin.cpu.B1, Pin.cpu.C0, Pin.cpu.C4)

    channels = tuple(range(1, 14))

    sensorTimer = pyb.Timer(8, freq=5000) # setting up timer for line sensor (ch.8)

    line = lineSensor(sensor_pins, Pin.cpu.C12, Pin.cpu.C10, sensorTimer) # setting up line sensor task object
    calibration = load_calibration(CALIBRATION_FILE,channels,MIN_SPAN) # defining calibration

    line.get_calibration(calibration["white"],calibration["black"]) # calibrating line sensor task object

    print("Line Calibration loaded successfully!")

    # -----------------------------------
    # IMU CALIBRATION
    # -----------------------------------
    imu_calibration = "imu_calibration.json" # file where IMU calibration lives
    
    i2c = I2C(2, I2C.CONTROLLER, baudrate=100_000)


    # Initialize IMU
    imu = IMU(i2c)


    pyb.delay(500)
    profile = imu_calibrate.load_calibration(imu_calibration, None)
    imu.write_calib_profile(profile)
    print("IMU calibration saved successfully!")

    bump = BumpSensor(Pin.cpu.B15, Pin.cpu.C11)
    # -----------------------------------
    # CODE FOR RECALIBRATION IF JSON IS DELETED OR RECALIBRATION IS REQUIRED
    # -----------------------------------
    '''
    print("Testing Calibration...")

    # Monitor sensor calibration, physically calibrate IMU while below code runs.
        initial_heading = imu.read_yaw()

        while True:
            sys, gyro, accel, mag = imu.calib_status()

            print("Gyro:", gyro, "Accel:", accel)
            print("Heading:", imu.read_yaw())
            print("Yaw rate:", imu.read_yaw_rate())
            relative_heading = ((imu.read_yaw() - initial_heading + 180) % 360) - 180
            print("Relative Heading:", relative_heading)
            
            if gyro == 3 and accel == 3:
                profile = imu.read_calib_profile()
                print("Profile:", list(profile))
                print("Length:", len(profile))
                print("Nonzero bytes:", sum(1 for x in profile if x != 0))
                imu.write_calib_profile(profile)
                imu_calibrate.save_calibration(imu_calibration, profile)
                imu_calibrate.load_calibration(imu_calibration, profile)
                print("IMU calibration complete")

                break        
            pyb.delay(500)
    '''

    # -----------------------------------
    # TASK OBJECT CREATION AND SCHEDULER'S TASK LIST
    # -----------------------------------
    controller_left = ClosedLoop(Kp=0.7, Ki=4.0, Vmin=-7.60, Vmax=7.60, dt=sample_time / 1000)
    controller_right =  ClosedLoop(Kp=0.7, Ki=4.0, Vmin=-7.60, Vmax=7.60, dt=sample_time / 1000)

    observer_left = Observer(Ao, Bo)
    observer_right = Observer(Ao, Bo)

    pwm_tim = Timer(4, freq=5_000)
    left_motor = MotorDriver.motor_driver(Pin.cpu.B9, Pin.cpu.B3, Pin.cpu.B6, pwm_tim, 4)

    left_encoder_tim = Timer(1, period=0xFFFF, prescaler=0)
    left_encoder = Encoder.Encoder(left_encoder_tim, Pin.cpu.A8, Pin.cpu.A9)

    right_motor = MotorDriver.motor_driver(Pin.cpu.B8, Pin.cpu.B5, Pin.cpu.B4, pwm_tim, 3)

    right_encoder_tim = Timer(3, period=0xFFFF, prescaler=0)
    right_encoder = Encoder.Encoder(right_encoder_tim, Pin.cpu.C6, Pin.cpu.C7)

    left_task = taskmotor(left_motor, left_encoder, 20, False, controller_left, sample_time, observer_left)
    right_task = taskmotor(right_motor, right_encoder, 20, False, controller_right, sample_time, observer_right)

    line_task = TaskLine(line, left_task, right_task, v_nom=5, Kp=0.3, imu=imu, Kp_yaw=4, yw_set=0.3, bump=bump)

    user_task = TaskUser(left_task, right_task, line_task)


    # Add the task to the scheduler's task list so that it can be iterated.
    cotask.task_list.append(cotask.Task(left_task.run(), name="Run Left", priority=2, profile=True, period=sample_time))
    cotask.task_list.append(cotask.Task(right_task.run(), name="Run Right", priority=2, profile=True, period=sample_time))
    cotask.task_list.append(cotask.Task(line_task.run(), name="Run Line", priority=1, profile=True, period=20))
    cotask.task_list.append(cotask.Task(user_task.run(), name="User Task", priority=0, profile=True, period=20))


    try:
        while(True):
            # Run the scheduler which will call `next()` on each task when it
            # needs to be dispatched.
            cotask.task_list.pri_sched()

    # Catch a "Ctrl-C" keystroke to break out of the program cleanly
    except KeyboardInterrupt:
        print(cotask.task_list.profile())
        # In lab you should do cleanup here, like turning motors off
        left_motor.disable()
        right_motor.disable()
        print('Program terminated')
    except StopIteration:
        left_motor.disable()
        right_motor.disable()



   # -----------------------------------
   # CODE FOR LIVE BAR GRAPH WHICH SHOWS CENTROID IN REAL TIME
   # -----------------------------------
    '''
   print("Starting live sensor readings.")
   print("Move the line across the array.")
   print("Press q to exit the graph.")

   plot_adc(line.read_averages, channels)

   # -----------------------------------
   # STEP 3.5: CENTROID TEST
   # -----------------------------------

   print("Starting centroid verification.")

   while True:

       command = input(
           "Move line, press Enter to measure (q to quit): "
       )

       if command.lower() == "q":
           break

       readings = line.read_averages()

       weights = line.normalize(readings)

       centroid, total_weight = line.centroid(readings)

       print("Raw readings:", list(readings))
       print("Normalized weights:", list(weights))
       print("Total weight:", total_weight)

       if centroid is None:
           print("Centroid undefined: no line detected.")
       else:
           print("Centroid: {:.2f} mm".format(centroid))
    '''


if __name__ == '__main__':
   main()