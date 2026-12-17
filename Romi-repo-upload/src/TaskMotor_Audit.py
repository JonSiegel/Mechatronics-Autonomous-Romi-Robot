from ClosedLoop import ClosedLoop, Observer
import MotorDriver
import Encoder
from time import ticks_us, ticks_diff, ticks_add
from array import array


# This task is the main communication with Romi's motion hardware, controlling when and how it's wheels move.
# This task also collects movement data from the encoder which can be called elsewhere
# This task utilizes the MotorDriver, Encoder, Dataclass, and ClosedLoop classes/files

class taskmotor:
    def __init__(self, Motor: MotorDriver, Encoder: Encoder, setpoint: float, go: bool, controller: ClosedLoop, sample:int, observer: Observer):
        self._setpoint = setpoint # must be in rad/s
        self._Motor = Motor
        self._Encoder = Encoder
        self.go = go
        self._controller = controller
        self.continuous = False
        self.sample = sample
        self._observer = observer


    def run(self):
        S0_INIT = 0
        S1_RUN = 1
        S2_DISABLE = 2
        motor_supply_voltage = 8.80

        state = 0  # state displayer


        while (True):
            try:
                if (state == S0_INIT):  
                    # Initializes the encoder, motor driver, and controller in between trials.
                    if not self.go: # motor will remain idle until a run is requested
                        yield state
                        continue

                    self._Encoder.zero()
                    self._Motor.enable()
                    self._Motor.set_effort(0)
                    self._controller.reset()
                    self._observer.reset() # observer position will match the zeroed encoder
                    

                    start = ticks_us()
                    deadline = ticks_add(start, self.sample*1000)

                    state = S1_RUN


                elif (state == S1_RUN):  
                    # Runs motor according to the setpoint and controller, assembles data values

                    if not self.go: #This accounts for the fact that movement can be stopped at any time.
                        state = S2_DISABLE
                        continue
                    # Accumulates Data
                    now = ticks_us()
                    if ticks_diff(deadline, now) <= 0:
                        #First, controller adjustment sequence:
                        self._Encoder.update()
                        feedback = self._observer.velocity
                        ctrl_output = self._controller.update(self._setpoint, feedback) #will be a duty cycle value
                        duty_cycle = (ctrl_output / motor_supply_voltage) * 100
                        self._Motor.set_effort(duty_cycle)
                        voltage_applied = (duty_cycle / 100) * motor_supply_voltage
                        self._observer.update(voltage_applied, self._Encoder.get_position() * (2 * 3.14) / 720)  # position in rad

                        if not self.continuous:
                            state = S2_DISABLE
                        else:
                            deadline = ticks_add(deadline, self.sample*1000)


                elif (state == S2_DISABLE): # This state is for when go flag is not set OR when motor trials are done
                    self._Motor.disable()
                    state = S0_INIT
                    self.go = False

            except KeyboardInterrupt:
                print("Tests Interrupted")
                self._Motor.disable()
                break

            yield state