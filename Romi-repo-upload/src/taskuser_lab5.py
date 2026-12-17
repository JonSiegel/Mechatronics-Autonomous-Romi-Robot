from pyb import USB_VCP, UART
from pyb import Switch
from dataclass import data

S0_MENU = 0
S1_WAIT = 1
S2_LEFT_MOTOR = 2
S3_RIGHT_MOTOR = 3
S4_EXIT = 4
S5_VELOCITY = 5
S6_GAIN_MENU = 6
S7_LINE_LOG = 7

def print_menu():
    print("+------------------------------------------------------------------------------+")
    print("| ME 4305 Romi Tuning Interface Help Menu                                      |")
    print("+-----+------------------------------------------------------------------------+")
    print("| h/H | Print help menu                                                        |")
    print("| k/K | Open gain menu (set gains Kp and Ki)                                   |")
    print("| f/F | Turn on/off line following                                             |")
    print("| c/C | Line follow for 20 s, log centroid, and print results                  |")
    print("| s/S | Line following with one line switch                                    |")
    print("| d/D | Enter the setpoint for the next closed-loop test                       |")
    print("| l/L | Trigger step response sequence on left motor and print results         |")
    print("| r/R | Trigger step response sequence on right motor and print results        |")
    print("| e/E | Exit program                                                           |")
    print("+-----+------------------------------------------------------------------------+")


class TaskUser:
    def __init__(self, left_task, right_task, line_task):
        self._left = left_task
        self._right = right_task
        self._line = line_task
        self.ser = USB_VCP()
        self.button = Switch()
        self.btn_prev = False

    def run(self):

        # printing flags start off (flags used in motor states and line logging state).
        # allows us to print out data column headers before printing out actual data lines.

        value: int = 0
        char_buf: list = []
        digits: set = set(map(str, range(10)))
        term: set = {"\r", "\n"}

        field = "none"

        state = S0_MENU

        while True:
            pressed = self.button.value()
            if pressed and not self.btn_prev:
                self._line.enabled = not self._line.enabled
                self._line.switch = self._line.enabled
                if self._line.enabled:
                    print("Line following with one line switch ON")
                else:
                    print("Line following with one line switch OFF")
            self.btn_prev = pressed

            if state == S0_MENU:
                print_menu()
                state = S1_WAIT

            elif state == S1_WAIT:
                if self.ser.any():
                    char_in = self.ser.read(1).decode()
                    print(char_in)
                    if char_in in {"h", "H"}:
                        state = S0_MENU
                    elif char_in in {"L", "l"}:
                        print("Left motor closed-loop response started")
                        self._left.go = True
                        state = S2_LEFT_MOTOR
                    elif char_in in {"R", "r"}:
                        print("Right motor closed-loop response started")
                        self._right.go = True
                        state = S3_RIGHT_MOTOR
                    elif char_in in {"E", "e"}:
                        print("Exiting program. Have a great day!")
                        state = S4_EXIT
                    elif char_in in {"k", "K"}:
                        print("Gain menu: p = set Kp, i = set Ki, b = back")
                        state = S6_GAIN_MENU
                    elif char_in in {"f", "F"}:
                        # enables line following
                        # click "f" to turn on/off
                        self._line.enabled = not self._line.enabled
                        if self._line.enabled:
                            print("Line following ON")
                        else:
                            print("Line following OFF")
                        state = S1_WAIT
                    elif char_in in {"s", "S"}:
                        # enables line following with a single lane switch
                        # click "s" to turn on/off
                        self._line.enabled = not self._line.enabled
                        self._line.switch = self._line.enabled
                        if self._line.enabled:
                            print("Line following with one line switch ON")
                        else:
                            print("Line following with one line switch OFF")
                        state = S1_WAIT
                    elif char_in in {"c", "C"}:
                        i = 0
                        self._line.log_i = 0
                        self._line.logging = True
                        self._line.enabled = True
                        state = S7_LINE_LOG
                    elif char_in in {"d", "D"}:
                        print("Enter setpoint [rad/s]")
                        field = "setpoint"
                        state = S5_VELOCITY
                    else:
                        print("Unknown command")

            # left motor state, waits for go flag to turn low, meaning left motor sequence is completed.
            # prints initial column headers in one pass through and then prints out one data line per successive pass through.
            # when buffer is full it turns printing off and sets state to S1_WAIT for scheduler.
            elif state == S2_LEFT_MOTOR:
                if not self._left.go:
                    state = S1_WAIT

            # right motor state, waits for go flag to turn low, meaning right motor sequence is completed.
            # prints initial column headers in one pass through and then prints out one data line per successive pass through.
            # when buffer is full it turns printing off and sets state to S1_WAIT for scheduler.
            elif state == S3_RIGHT_MOTOR:
                if not self._right.go:
                    state = S1_WAIT

            # sets left/right/enabled flags low and doesn't set another state.
            # if we get to here, every future return from scheduler will come back here.
            elif state == S4_EXIT:
                self._left.go = False
                self._right.go = False
                self._line.enabled = False

            # allows user to select proportional gain or integral gain.
            # empties char_buf and sets field to determine velocity state entry point
            # sets state = S5_VELOCITY to yield, scheduler will go there upon re-entry.
            elif state == S6_GAIN_MENU:
                if self.ser.any():
                    char_in = self.ser.read(1).decode()
                    if char_in in {"p", "P"}:
                        print("Enter Kp [V/(rad/s)] (0 to 5):")
                        field = "kp"
                        char_buf = []
                        state = S5_VELOCITY
                    elif char_in in{"b", "B"}:
                        state = S0_MENU
                    elif char_in in{"i", "I"}:
                        print("Enter Ki [V/(rad/s)] (0 to 5, We do not recommend going beyond 2.0):")
                        field = "ki"
                        char_buf = []
                        state = S5_VELOCITY
                    else:
                        print("Gain menu: p = set Kp, i = set Ki, b = back")

            # first if statement allows early exit during line following / line logging if f is pressed.
            # for else statement, once logging is complete after 20 seconds, we disable line following so taskLineJon goes back to waiting state.
            # for i < line logging final increment count--> print out the time and the centroid, once per pass through.
            # once i > line logging final increment count --> set state = S1_WAIT to yield, scheduler will go there upon re-entry.
            elif state == S7_LINE_LOG:
                state = S1_WAIT

            # first if statement checks if there was a keystroke, decodes it, and sets it equal to char_in
            # if char_in is a digit, '-', '.', or backspace, append it to char_buf and echo it to the PuTTY terminal
            # if char_in is "r"/"l", set value equal to what's in char_buf, if there's anything in char_buf
            # checks for if there's a field, and depending on field will ensure value is in range
            # if value is in range, the corresponding variables are set to value, char_buf is cleared, and state is set back to S1_WAIT
            elif state == S5_VELOCITY:
                if self.ser.any():
                    char_in = self.ser.read(1).decode()
                    if char_in in digits:
                        self.ser.write(char_in)
                        char_buf.append(char_in)
                    elif char_in == "-" and len(char_buf) == 0:
                        self.ser.write(char_in)
                        char_buf.append(char_in)
                    elif char_in == "." and len(char_buf) > 0 and "." not in char_buf:
                        self.ser.write(char_in)
                        char_buf.append(char_in)
                    elif char_in == "\x7f" and len(char_buf) > 0:
                        self.ser.write(char_in)
                        char_buf.pop()
                    elif char_in in term:
                        if len(char_buf) == 0:
                            self.ser.write("\r\n")
                            self.ser.write("Value not changed\r\n")
                            char_buf = []
                            state = S1_WAIT
                        elif char_buf != ["-"]:
                            self.ser.write("\r\n")
                            value = float("".join(char_buf))
                            if field == "setpoint":
                                if value > 40:
                                    print("Value too high")
                                    char_buf = []
                                elif value < -40:
                                    print("Value too low")
                                    char_buf = []
                                else:
                                    self._left._setpoint = value
                                    self._right._setpoint = value
                                    self.ser.write(f"Value set to {value}\r\n")
                                    state = S1_WAIT
                                    char_buf = []
                            elif field == "kp":
                                if value > 5:
                                    print("Kp too high")
                                    char_buf = []
                                elif value < 0:
                                    print("Kp too low")
                                    char_buf = []
                                else:
                                    self._left._controller._Kp = value
                                    self._right._controller._Kp = value
                                    self.ser.write(f"Kp set to {value}\r\n")
                                    state = S1_WAIT
                                    char_buf = []
                            elif field == "ki":
                                if value > 5:
                                    print("Ki too high")
                                    char_buf = []
                                elif value < 0:
                                    print("Ki too low")
                                    char_buf = []
                                else:
                                    self._left._controller._Ki = value
                                    self._right._controller._Ki = value
                                    self.ser.write(f"Ki set to {value}\r\n")
                                    state = S1_WAIT
                                    char_buf = []
                        else:
                            pass


            yield state








