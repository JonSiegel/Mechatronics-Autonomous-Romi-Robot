from micropython import const
from struct import calcsize, unpack_from
import pyb


#Bit Types:
# b"<B" = unsigned char (1 byte)
# b"<b" = signed char (1 byte)
# b"<h" = signed short (2 bytes)
# b"<hh" = 2 signed shorts (4 bytes)
# b"<hhh" = 3 signed shorts (6 bytes)



class IMU:
    DEV_ADDR = const(0x28)
    CONFIG_MODE = const(0x00)
    IMU_MODE = const(0x08)
    ACC_ONLY = const(0x01)
    GYROONLY = const(0x03)

    class reg:
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        EUL_HEADING = (const(0x1A), b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        OPR_MODE = (const(0x3D), b"<B")
        CALIB_STAT = (const(0x35), b"<B")
        GYRO_DATA_Z = (const(0x18), b"<h") #<h means it will read 2 bytes, both MSB and LSB
        CALIB_ALL = (const(0x55), b"<22B") #all offsets and radii
        SYS_TRIGGER = (const(0x3F), b"<B")
            
    


    def __init__(self, i2c):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

    def read_reg(self, reg):
        # Determine number of bytes to read
        length = calcsize(reg[1])
        # Create a memoryview object of the right size
        buf = memoryview(self._buf)[:length]
        # Read from the I2C bus into the memoryview
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])
        # Unpack the bytes into a tuple
        return unpack_from(reg[1], buf)

    def write_reg(self, value, reg):
        self._i2c.mem_write(value, self.DEV_ADDR, reg[0])
        
    def opmode_config(self, value):
            value = value & 0x0F #bitwise "and" mask to make sure we do not override the first 4 bits of op_mode
            reg = self.reg.OPR_MODE
            self.write_reg(value, reg)

            if value == self.CONFIG_MODE:
                pyb.delay(20)
            else:
                pyb.delay(10)

    def calib_status(self): #this checks how calibrated our machine is
        calib_status = self.read_reg(self.reg.CALIB_STAT)[0]
        sys_stat = calib_status >> 6 & 0x03
        gyro_stat = calib_status >> 4 & 0x03
        accel_stat = calib_status >> 2 & 0x03
        mag_stat = calib_status & 0x03
        return (sys_stat, gyro_stat, accel_stat, mag_stat)

    def read_yaw_rate(self):
        gyro_z = self.read_reg(self.reg.GYRO_DATA_Z)[0] #returns in deg/s
        return -1 * (gyro_z / 16)

    def read_yaw(self):
        heading = self.read_reg(self.reg.EUL_HEADING)[0] #returns in degrees
        return -1* (heading / 16)

    def read_calib_profile(self):
        self.opmode_config(self.CONFIG_MODE)
        calib_profile = self.read_reg(self.reg.CALIB_ALL)
        self.opmode_config(self.IMU_MODE)
        return bytes(calib_profile) #makes this immutable so it cannot be changed accidentally

    def write_calib_profile(self, profile):
        if len(profile) != 22:
            raise ValueError("Profile must be 22 bytes")

        self.opmode_config(self.CONFIG_MODE)
        self.write_reg(profile, self.reg.CALIB_ALL)
        self.opmode_config(self.IMU_MODE)

    def reset(self):
    # Trigger system reset
        self.write_reg(0x20, self.reg.SYS_TRIGGER)

    # Wait for the BNO055 to reboot
        pyb.delay(700)

    # Return to IMU fusion mode    

    def euler(self):
        head, roll, pitch = self._read_reg(self.reg.EUL_DATA_ALL)
        return (head / 16, roll / 16, pitch / 16)

'''
Use the below code to reset and recalibrate IMU in case we go haywire:
imu = IMU(i2c)

    # Reset BNO055
    imu.reset()

    # Verify that reset returned it to CONFIGMODE
    mode = imu.read_reg(imu.reg.OPR_MODE)[0] & 0x0F
    print("Mode after reset:", hex(mode))

    if mode != imu.CONFIG_MODE:
        raise RuntimeError("IMU did not reset into CONFIGMODE")

    # Enable fusion mode
    imu.opmode_config(imu.IMU_MODE)

    # Verify fusion mode
    mode = imu.read_reg(imu.reg.OPR_MODE)[0] & 0x0F
    print("Mode after initialization:", hex(mode))

    pyb.delay(500)

    initial_heading = imu.read_yaw()

    profile = imu.read_calib_profile()
    print("Profile:", list(profile))
    print("Length:", len(profile))
    print("Nonzero bytes:", sum(1 for x in profile if x != 0))
    imu.write_calib_profile(profile)
    imu_calibrate.save_calibration(imu_calibration, profile)
    imu_calibrate.load_calibration(imu_calibration, profile)
    print("IMU calibration complete")




    while True:
        heading = imu.read_yaw()
        yaw_rate = imu.read_yaw_rate()

        relative_heading = (
            (heading - initial_heading + 180) % 360
        ) - 180

        print("Relative Heading: {:.2f} deg | Yaw Rate: {:.2f} deg/s"
            .format(relative_heading, yaw_rate))

        pyb.delay(100)

'''