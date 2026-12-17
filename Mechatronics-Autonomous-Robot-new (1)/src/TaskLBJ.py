import pyb
from time import ticks_ms, ticks_diff
from sensorDriver import lineSensor
from TaskMotor_Audit import taskmotor
from array import array
import gc
from math import pi



class TaskLine:
    def __init__(self, line, left_task, right_task, v_nom, Kp, imu, Kp_yaw, yw_set, bump):
        self._line = line
        self._left = left_task
        self._right = right_task
        self._v_nom = v_nom
        self._Kp = Kp
        self._imu = imu
        self._Kp_yaw = Kp_yaw
        self._yw_set = yw_set
        self._bump = bump

        self.enabled = False # task user turns this high when line-following is requested

        self._dv_max = 5 # line-following steering correction limit [rad/s]
        self._delta_omega_max = 2 # yaw-rate (IMU) steering correction limit [rad/s]

        self._left_step = 0.20
        self._right_step = 0.20
        self._last_side = 1 # flips between -1 or 1 depending on which side of Romi centroid was last seen on
        self._v_search = 5.0 # outside wheel uses this to return to line, inside wheel uses this minus a steering correction


        # line departure (lab 7) items:
        self.wheel_radius = 0.036 #meters
        self.line_spacing = 0.2 #meters
        self.switch_distance = 0.09 #meters
        self.heading_start = 0 #initial IMU heading reading
        self.d_lat = 0 #initial lateral calculation
        self.direction = -1 #1 for left, -1 for right
        self.prev_tick = None
        self.depart_time = 3000 # how long to line-follow before departure
        self.lost_off_time = 10000
        self._follow_start = 0 # the time line-following started
        self._departed = False # departs only once per run
        self.stop_weight = 10 # when Romi reaches black bar at end of line
        self.turn_weight = 0.75 #white bar, romi must go backwards

        self.circle_time = 4500 # wait until we're on straight away to circle to get circle ref heading/position
        self.circle_min_counts = 3000 # make sure we're in circle before doing heading check
        self.circle_exit_tol = 10 # if we're within this tolerance of the circle ref heading we exit circle
        self.circle_exit_counts = 800 # distance we drive out of circle before beginning line following again

        self.switch = False # ensure line switch only when "s"/"S" is pressed
    
    def stop(self):
        self._left.go = False # turns off the left motor
        self._right.go = False # turns off the right motor
        self._left.continuous = False # sends task motor to disable state instead of restarting data collection count
        self._right.continuous = False # sends task motor to disable state instead of restarting data collection count

    def go(self):
            self._left.go = True # turns on the left motor
            self._right.go = True # turns on the right motor
            self._left.continuous = True # sends task motor to enable state for continuous operation
            self._right.continuous = True # sends task motor to enable state for continuous operation

    def setWheelTargets(self, left_target, right_target):
        # moves each wheel setpoint towards its requested target, limited to one step per pass through
        # keeps setpoint changes small enough for the inner wheel-speed loops to track smoothly
        left_change = left_target - self._left._setpoint # how far left setpoint is from its target
        right_change = right_target - self._right._setpoint # how far right setpoint is from its target
        self._left._setpoint += max(
        -self._left_step, min(self._left_step, left_change) # assures set point for left motor doesn't change by more than step value in a single pass through
        )
        self._right._setpoint += max(
            -self._right_step, min(self._right_step, right_change) # same as previous note but for right motor
        )


    def LineDepart(self): # only for line switching
        self.heading_start = self._imu.read_yaw() * pi / 180 # initial heading when this function is called upon departure
        self.d_lat = 0 # lateral distance traveled starts at 0
        self.prev_tick = ticks_ms()

    def YawRate_Feedback(self, set_yawrate): # only for line-switching
        # reads current yaw rate and calculates error from set_yawrate, the yaw rate passed in by S4 (yw_set) or S5 (-yw_set)
        # P control converts the error into a wheel speed difference needed for the departure and refinding curves
        yaw_rate = self._imu.read_yaw_rate() * pi / 180
        err_yawrate = set_yawrate - yaw_rate
        delta_omega = self._Kp_yaw * err_yawrate
        delta_omega = max(-self._delta_omega_max, min(self._delta_omega_max, delta_omega)) #make this a limit between 3 and -3
        left_yw_target = self._v_nom - delta_omega
        right_yw_target = self._v_nom + delta_omega
        self.setWheelTargets(left_yw_target, right_yw_target)

    def UpdateLatDisp(self): # only for line-switching
        #calculate elapsed time
        current_tick = ticks_ms()
        dt = ticks_diff(current_tick, self.prev_tick) / 1000
        self.prev_tick = current_tick

        # read the angle
        heading = self._imu.read_yaw() * pi / 180

        psi = ((heading - self.heading_start + pi) % (2 * pi) - pi)

        omega_left = self._left._Encoder.get_velocity() * 1e6 * 2 * pi / 1440 # obtaining speed value from encoder driver
        omega_right = self._right._Encoder.get_velocity() * 1e6 * 2 * pi / 1440 # obtaining speed value from encoder driver

        v_forward = (self.wheel_radius/2)*(omega_left + omega_right) # calculating forward speed

        self.d_lat += v_forward*psi*dt # calculating lateral distance, one update per pass through

    def LineFollow(self, centroid): # used for line following in circle, allows us to stay in circle state and line follow
        yhat = centroid
        if yhat > 0:  # line is left of center, slow left wheel to steer left
            self._last_side = 1
            correction = min(self._dv_max, self._Kp * yhat)
            left_target = self._v_nom - correction
            right_target = self._v_nom
        elif yhat < 0:  # line is right of center, slow right wheel to steer right
            self._last_side = -1
            correction = min(self._dv_max, self._Kp * -centroid)
            left_target = self._v_nom
            right_target = self._v_nom - correction
        else:  # if on centroid, keep going at nominal speed
            left_target = self._v_nom
            right_target = self._v_nom
        self.setWheelTargets(left_target, right_target)


    def run(self):
        S1_WAIT = 1
        S2_FOLLOW = 2
        S3_LOST = 3
        S4_DEPART = 4
        S5_REFIND = 5
        S6_BACKWARD = 6
        S7_PIVOT = 7
        S8_FORWARDSET = 8
        S9_BUMPMOVE = 9
        S10_CIRCLE = 10
        S11_EXITCIRCLE = 11

        pivots = [-101, 80, 82, -176, 90, -90, -45, 45] #list of yaw angles (relative) in order for Romi pivots
        fwds = [1155, 1628, 2100, 2100, 800] #list of straightaway distances (in encoder counts) that Romi will need for off-line movement
        bkwds = [100, 2535] #backup garage, backup from cup, angled backup to end

        state = S1_WAIT

        while True:
            if not self.enabled and state != S1_WAIT:
                self.stop()
                state = S1_WAIT
            if state == S1_WAIT:
                if self.enabled:
                    self._left.continuous = True # allows line-following to go until manually turned off
                    self._right.continuous = True # allows line-following to go until manually turned off
                    self._left._setpoint = self._v_nom # setpoint is nominal speed defined in main task call
                    self._right._setpoint = self._v_nom # setpoint is nominal speed defined in main task call
                    self._left.go = True # motor turned on
                    self._right.go = True # motor turned on
                    self._follow_start = ticks_ms() # used as reference to determine when departure should occur
                    self._departed = False # turned high after departure

                    pivot_idx = 0 #index tracker for pivots
                    fwd_idx = 0 #index tracker for forward movements
                    bkwd_idx = 0 #idx tracker for backward movements




                    #Flags to take care of different phases
                    lost_off = False #lost mode or turn mode
                    garage_start = False #pre-bump sensor
                    garage_end = False #post-bump
                    cup = False #flag for the cup portion
                    pivot_settle_start = None
                    circle = False
                    end = False
                    gc.collect()
                    state = S2_FOLLOW

            elif state == S2_FOLLOW:


                if not self.enabled: # allows us to stop at any point
                    self.stop()
                    state = S1_WAIT
                # criteria for departure to occur: departure hasn't occurred yet, departure time is elapsed, and switch flag is set high
                elif not self._departed and ticks_diff(ticks_ms(), self._follow_start) >= self.depart_time and self.switch:
                    self.switch = False
                    self._departed = True
                    self.LineDepart()
                    state = S4_DEPART
                else:
                    # only does this if statement once after the elapsed time (garage start always true after first turned high)
                    if not garage_start and ticks_diff(ticks_ms(), self._follow_start) >= self.lost_off_time:
                        lost_off = True
                        garage_start = True
                    centroid, total_weight = self._line.centroid()
                    
                    # This is where Romi loses the line at start of parking garage. Also come back here after cup push and return to line,
                    # where we begin regular line-following behavior with lost_off == False
                    if centroid is None or total_weight < 0.5: # if no centroid is found, enter lost state
                        if lost_off == False and end == False:
                            state = S3_LOST
                        elif lost_off == False and end == True:
                            current_yaw = self._imu.read_yaw()
                            state = S7_PIVOT
                        else:
                            current_left_encoder = self._left._Encoder.get_position()
                            current_right_encoder = self._right._Encoder.get_position()
                            current_yaw = self._imu.read_yaw()
                            state = S8_FORWARDSET

                    # Once we've set circle flag high (after realigning with line following return from cup push) we wait an elapsed time
                    # and go to the S10_CIRCLE
                    elif circle == True and ticks_diff(ticks_ms(), circle_start) >= self.circle_time:
                        circle = False
                        circle_start_heading = self._imu.read_yaw()
                        circle_position_start = self._left._Encoder.get_position()
                        state = S10_CIRCLE

                    # Normal line-following behavior
                    else:
                        yhat = centroid
                        if yhat > 0: # line is left of center, slow left wheel to steer left
                            self._last_side = 1
                            correction = min(self._dv_max, self._Kp * yhat)
                            left_target = self._v_nom - correction
                            right_target = self._v_nom 
                        elif yhat < 0: # line is right of center, slow right wheel to steer right
                            self._last_side = -1
                            correction = min(self._dv_max, self._Kp * -centroid)
                            left_target = self._v_nom 
                            right_target = self._v_nom - correction
                        else: # if on centroid, keep going at nominal speed
                            left_target = self._v_nom
                            right_target = self._v_nom
                        self.setWheelTargets(left_target, right_target)


            elif state == S3_LOST: # used for line-following and line-switching
                if not self.enabled: # allows us to stop at any point
                    self.stop()
                    state = S1_WAIT
                else:
                    centroid, total_weight = self._line.centroid()
                    if centroid is not None and total_weight > 0.5: # if centroid is refound go back to line following
                        state = S2_FOLLOW
                    else: # refinding the line by adjusting wheel speeds depending on what side centroid was last on
                        if self._last_side > 0:
                            self.setWheelTargets(
                                self._v_search - self._dv_max,
                                self._v_search)
                        else:
                            self.setWheelTargets(
                                self._v_search,
                                self._v_search - self._dv_max)

                            
            elif state == S4_DEPART: # used only for line-switching
                if not self.enabled: # allows us to stop at any point
                    self.stop()
                    state = S1_WAIT
                else: # will keep doing this until lateral distance passes switch distance.
                      # updates yaw rate error in function, using yw_set value we set in main call
                      # uses function to update lateral displacement to determine when we're at switching distance
                    self.YawRate_Feedback(self.direction * self._yw_set)
                    self.UpdateLatDisp()
                    if self.direction * self.d_lat >= self.switch_distance:
                        state = S5_REFIND


            elif state == S5_REFIND: # used only for line-switching
                if not self.enabled: # allows us to stop at any point
                    self.stop()
                    state = S1_WAIT
                else:
                    new_yaw_sp = -self._yw_set # flips curve used for initial departure for refinding adjacent line
                    self.YawRate_Feedback(self.direction * new_yaw_sp)
                    self.UpdateLatDisp()
                    centroid, total_weight = self._line.centroid()
                    if centroid is not None and total_weight > 0.3: # if centroid has been refound, return to line following
                        state = S2_FOLLOW

            elif state == S6_BACKWARD: # used for line-following and line-switching

                back_left = (self._left._Encoder.get_position() - current_left_encoder)
                back_right = (self._right._Encoder.get_position() - current_right_encoder)
                
                # Average wheel travel estimates forward travel of Romi's center.
                backward_counts = (back_left + back_right) / 2

                target_count = bkwds[bkwd_idx]
                # Once we've gone backwards to target value
                if backward_counts <= -target_count:
                    # first time going backwards is at end of garage after hitting wall, where we want to pivot
                    garage_end = True
                    current_yaw = self._imu.read_yaw()
                    state = S7_PIVOT
                    bkwd_idx += 1
                else:
                    self.setWheelTargets(-self._v_nom, -self._v_nom)

            elif state == S7_PIVOT:
                new_yaw = self._imu.read_yaw()
                yaw_change = (new_yaw - current_yaw + 180) % 360 - 180

                # Turn until within 2 degrees of the requested rotation.
                if pivot_settle_start is None:
                    if abs(yaw_change) >= abs(pivots[pivot_idx]) - 2:
                        pivot_settle_start = ticks_ms()
                    else:
                        if pivots[pivot_idx] > 0:
                            self._left._setpoint = -self._v_nom
                            self._right._setpoint = self._v_nom
                        elif pivots[pivot_idx] < 0:
                            self._left._setpoint = self._v_nom
                            self._right._setpoint = -self._v_nom

                # Stay in S7 while the wheels settle. Set wheel setpoints to 0 rad/s, calculates wheel velocities on each return. If
                # wheels are still moving, retake start time. Once wheels have settled for 100 ms, move on.
                if pivot_settle_start is not None:
                    self._left._setpoint = 0.0
                    self._right._setpoint = 0.0

                    omega_left = (
                        self._left._Encoder.get_velocity() * 1e6 * 2 * pi / 1440
                    )
                    omega_right = (
                        self._right._Encoder.get_velocity() * 1e6 * 2 * pi / 1440
                    )

                    if abs(omega_left) > 0.5 or abs(omega_right) > 0.5:
                        pivot_settle_start = ticks_ms()

                    # Once wheels have settled (no velocity) for 100 ms, we can move on
                    elif ticks_diff(ticks_ms(), pivot_settle_start) >= 100:
                        if garage_start and not garage_end and not cup: # First time thru we go into S9, where we drive forward until hitting wall
                            state = S9_BUMPMOVE
                        # Second time thru, after hitting the wall and reversing. At this point robot is facing parking garage exit direction
                        elif garage_end and not end:
                            cup = True
                            current_left_encoder = (
                                self._left._Encoder.get_position()
                            )
                            current_right_encoder = (
                                self._right._Encoder.get_position()
                            )
                            state = S8_FORWARDSET
                        elif garage_end and end:
                            current_left_encoder = (
                                self._left._Encoder.get_position()
                            )
                            current_right_encoder = (
                                self._right._Encoder.get_position()
                            )
                            state = S6_BACKWARD                       


                        # iterate pivot list index for next return, reset settle start for next return
                        pivot_idx += 1
                        pivot_settle_start = None

                        if fwd_idx == len(fwds) and not end:
                            lost_off = False
                            circle = True
                            circle_start = ticks_ms()
                            state = S2_FOLLOW

                        if pivot_idx == len(pivots) and end:
                            self.stop()
                            self.enabled = False
                            state = S1_WAIT


            elif state == S8_FORWARDSET:
                self.setWheelTargets(self._v_nom, self._v_nom)

                left_travel = (
                    self._left._Encoder.get_position() - current_left_encoder
                )
                right_travel = (
                    self._right._Encoder.get_position() - current_right_encoder
                )

                # Average wheel travel estimates forward travel of Romi's center.
                forward_counts = (left_travel + right_travel) / 2

                if forward_counts >= fwds[fwd_idx]:
                    if garage_end == True and cup == True:
                        current_yaw = self._imu.read_yaw()
                        state = S7_PIVOT
                    else:
                    # Capture heading where the pivot actually starts.
                        current_yaw = self._imu.read_yaw()
                        state = S7_PIVOT
                    fwd_idx += 1

                else: # Drive forwards until we've reached desired distance from forwards index
                    self.setWheelTargets(self._v_nom, self._v_nom)        

            
            # Moves forward indefinitely until bump switch is pressed, then records position and enters backward state
            elif state == S9_BUMPMOVE:
                if self._bump.pressed():
                    current_left_encoder = self._left._Encoder.get_position()
                    current_right_encoder = self._right._Encoder.get_position()
                    state = S6_BACKWARD
                else:
                    self.setWheelTargets(self._v_nom, self._v_nom)

            elif state == S10_CIRCLE:
                centroid, total_weight = self._line.centroid()
                circle_heading = self._imu.read_yaw()
                circle_position = self._left._Encoder.get_position()

                heading_diff = (circle_heading - circle_start_heading + 180) % 360 - 180
                traveled_distance = circle_position - circle_position_start # left wheel counts since entering circle state

                # heading check happens once in circle as opposed to on straight-away before circle
                # heading check: if we are within the exit tolerance (10 degrees) of the initial heading, enter circle exit state
                if traveled_distance >= self.circle_min_counts and abs(heading_diff) <= self.circle_exit_tol:
                    current_left_encoder = self._left._Encoder.get_position()
                    current_right_encoder = self._right._Encoder.get_position()
                    state = S11_EXITCIRCLE
                elif centroid is not None: # keep following the circle line
                    self.LineFollow(centroid)

            elif state == S11_EXITCIRCLE:
                self.setWheelTargets(self._v_nom, self._v_nom)
                exit_counts = ((self._left._Encoder.get_position() - current_left_encoder)
                               + (self._right._Encoder.get_position() - current_right_encoder)) / 2
                if exit_counts >= self.circle_exit_counts:
                    state = S2_FOLLOW
                    end = True

            yield state


