from micropython import const
from struct import calcsize, unpack_from
import json
import math
from pyb import I2C
from time import sleep_ms

class BNO055:
    '''BNO055 IMU driver'''

    # BNO055 addresses (hex)
    DEV_ADDR                 = 0x28   # IMU device address (I2C)
    CALIB_STAT_REGISTER      = 0x35   # calibration status register
    OPR_MODE_REGISTER        = 0x3D   # operating mode register
    AXIS_MAP_CONFIG_REGISTER = 0x41   # axis remap register
    AXIS_MAP_SIGN_REGISTER   = 0x42   # axis sign remap register
    AXIS_MAP_CONFIG          = 0x24   # axis config
    AXIS_MAP_SIGN            = 0x05   # sign config
    START_REG                = 0x55   # start of the 22 calibration bytes (0x55-0x6A)

    import pyb
    buf = bytearray(1)
    save_cal = bytearray(22)
    #my_i2c = pyb.I2C(1, pyb.I2C.MASTER)

    # Operating modes
    CONFIG  = 0x00      # config mode
    IMUPLUS = 0x08      # gyro + accel, no magnetometer
    filename = "BNO_calibration.json"

    def change_mode(self, mode):
        '''Changes IMU operating mode'''
        self._i2c.mem_write(mode, self.DEV_ADDR, self.OPR_MODE_REGISTER)

    def read_BNO(self, buf):
        '''Reads from the IMU data register'''
        self._i2c.mem_read(buf, self.DEV_ADDR, self.CALIB_STAT_REGISTER)
        mag_stat=  buf[0]    & 0b11     # read magnetometer data
        acc_stat = buf[0]>>2 & 0b11     # read accelerometer data
        gyr_stat = buf[0]>>4 & 0b11     # read gyroscope data
        sys_stat = buf[0]>>6 & 0b11
        return mag_stat, acc_stat, gyr_stat, sys_stat

    def calibrate_BNO(self, filename):
        '''IMU calibration routine'''
        
        self.change_mode(self.CONFIG)
        # Apply axis and sign remap to saved configuration
        self._i2c.mem_write(self.AXIS_MAP_CONFIG, self.DEV_ADDR, self.AXIS_MAP_CONFIG_REGISTER)
        self._i2c.mem_write(self.AXIS_MAP_SIGN, self.DEV_ADDR, self.AXIS_MAP_SIGN_REGISTER)

        self.change_mode(self.IMUPLUS)
        # Read continuously from IMU data register and break out of loop when calibrated
        while True:
                mag_stat, acc_stat, gyr_stat, sys_stat = self.read_BNO(self.buf)
                print(f"mag_stat: {mag_stat}, acc_stat: {acc_stat}, gyr_stat: {gyr_stat}, sys_stat: {sys_stat}")
                if (gyr_stat & acc_stat) == 3:
                    break
                
        print("IMU Calibrated")

        self.change_mode(self.CONFIG)
        self._i2c.mem_read(self.save_cal, self.DEV_ADDR, self.START_REG)  # read and save calibration data

        self.change_mode(self.IMUPLUS)
        # Write saved calibration data to a JSON file to avoid subsequent recalibrations on
        with open(filename, "w") as file:
                json.dump({ "mode": "IMUPLUS",
                "mode_code": self.IMUPLUS,
                "axis_map_config": self.AXIS_MAP_CONFIG,
                "axis_map_sign": self.AXIS_MAP_SIGN,
                "mounting": "Chip face down (Z down), remapped: flip X and Z",
                "calibration": list(self.save_cal),      
            }, file)

    def load_calibration(self, filename):
        '''Loads and applies saved calibration data from a JSON file if valid.'''
        try:
            with open(filename, "r") as file:
                data = json.load(file)

            # Search dictionary for saved calibration data
            cal_data = data.get("calibration")
            # Validate data length (must be 22 bytes) and mode
            if not cal_data or len(cal_data) != 22:
                print("Calibration file invalid: incorrect length.")
                return False

            # Retrieve IMU mode from dictionary containing JSON data
            if data.get("mode_code") != self.IMUPLUS:
                print("Calibration file mode mismatch.")
                return False

            print("Loading saved calibration from file...")
            self.change_mode(self.CONFIG)
            
            # Apply axis and sign remap based on saved dictionary data
            self._i2c.mem_write(data.get("axis_map_config", self.AXIS_MAP_CONFIG), self.DEV_ADDR, self.AXIS_MAP_CONFIG_REGISTER)
            self._i2c.mem_write(data.get("axis_map_sign", self.AXIS_MAP_SIGN), self.DEV_ADDR, self.AXIS_MAP_SIGN_REGISTER)
            
            # Write the 22 calibration bytes to the sensor
            cal_bytes = bytearray(cal_data)
            self._i2c.mem_write(cal_bytes, self.DEV_ADDR, self.START_REG)
            
            self.change_mode(self.IMUPLUS)
            print("Calibration successfully loaded and applied.")
            return True

        except (OSError, ValueError, KeyError) as e:
            # If JSON data unavailable, prompt user to recalibrate
            print(f"Could not load calibration file ({e}); fresh calibration required.")
            return False

    def euler(self):
            '''Return Euler vector (heading, roll, pitch) in radians'''
            head, roll, pitch = self._read_reg(BNO055.reg.EUL_DATA_ALL)
            return (
                math.radians(head / 16), 
                math.radians(roll / 16),
                math.radians(pitch / 16)
            )
    
    def heading(self):
        '''Return heading in radians'''
        return self.euler()[0]

    def yaw_rate(self):
        '''Return chassis yaw rate in rad/s'''
        gyro_z = self._read_reg(BNO055.reg.GYR_Z)[0]
        return math.radians(gyro_z / 16)

    def wrap_angle(self, heading, heading_start):
        '''Returns wrapped relative heading psi in radians (-pi, pi)'''
        return (heading - heading_start + math.pi) % (2 * math.pi) - math.pi

    class reg:
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        EUL_HEADING = (const(0x1A), b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        GYR_Z = (const(0x18), b"<h")

    def __init__(self, i2c):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

    def _read_reg(self, reg):
        # Determine number of bytes to read
        length = calcsize(reg[1])

        # Create a memoryview object of the right size
        buf = memoryview(self._buf)[:length]

        # Read from the I2C bus into the memoryview
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])

        # Unpack the bytes into a tuple
        return unpack_from(reg[1], buf)


if __name__ == '__main__':

    # Calibration filename
    cal_file = "BNO_calibration.json"
     # Initialize I2C interface
    i2c = I2C(1)
    # Instantiate the IMU driver
    imu = BNO055(i2c)

    if not imu.load_calibration(cal_file):
        print("No valid calibration profile found. Starting IMU calibration...")
        imu.calibrate_BNO(cal_file)

    while True:
        heading, roll, pitch = imu.euler()
        print("Heading: {:.2f}, Roll: {:.2f}, Pitch: {:.2f}".format(heading, roll, pitch))
        sleep_ms(100)