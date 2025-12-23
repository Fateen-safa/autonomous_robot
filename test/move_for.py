import smbus
import time
import struct
import sys
from arm_controller import reach_for_cup, grab_cup, pour_cup, put_cup, initial_pos, getServoPos, turn_off_servos
from time import sleep
import math

# Set the I2C bus number, usually 1
I2C_BUS = 3

# Set the I2C address of the 4-ch encoder motor driver
MOTOR_ADDR = 0x34 

#Register address
ADC_BAT_ADDR = 0x00
MOTOR_TYPE_ADDR = 20 #Set the encoder motor type
MOTOR_ENCODER_POLARITY_ADDR = 21 #Set the polarity of the encoder
#If the motor speed can not be controlled, either rotating at the fastest speed or stopping, the value of this address can be reset
#Range: 0 or 1, default: 0
MOTOR_FIXED_PWM_ADDR = 31 #PWM(-100~100)Fixed PWM control, open-loop control, range: (-100~100)
MOTOR_FIXED_SPEED_ADDR = 51 #Fixed speed control, closed-loop control
MOTOR_ENCODER_TOTAL_ADDR = 60 #Total pulse value of each of the four encoder motors
#If the number of pulses per revolution of the motor is known as U, and the diameter of the wheel is known as D, the distance traveled by each wheel can be obtained by counting the pulses
#(P/U) * (3.14159*D) For example, if the total number of pulses for motor 1 is P, the distance traveled is (P/U) * (3.14159*D)
#The number of pulses per revolution U for different motors can be tested manually by rotating 10 revolutions and reading the pulse count, and then taking the average value to obtain


#Motor type values
MOTOR_TYPE_WITHOUT_ENCODER = 0
MOTOR_TYPE_TT = 1
MOTOR_TYPE_N20 = 2
MOTOR_TYPE_JGB37_520_12V_110RPM = 3 #Magnetic ring rotates 44 pulses per revolution, reduction ratio: 90, default

#Motor type and encoder direction polarity
MotorType = MOTOR_TYPE_JGB37_520_12V_110RPM
MotorEncoderPolarity = 0

bus = smbus.SMBus(I2C_BUS)
speed1 = [30, 30, 0, 0]
speed_test = [50, -50, 50, -50]
speed2 = [50,50,0,0]
stop = [0,0,0,0]

rotate_right = [-50, 50, -50, 50]
rotate_left = [50, -50, 50, -50]

move_forward = [30, -30, -30, 30]
move_backward = [-50, 50, 50, -50]

pwm1 = [100,-100,-100,100]
pwm2 = [-100,-100,-100,-100]
pwm3 = [0,0,0,0]

image_size = 256

def Motor_Init(): #initialize motor
    bus.write_byte_data(MOTOR_ADDR, MOTOR_TYPE_ADDR, MotorType)  #Set the motor type``
    time.sleep(0.5)
    bus.write_byte_data(MOTOR_ADDR, MOTOR_ENCODER_POLARITY_ADDR, MotorEncoderPolarity)  #Set the polarity of the encoder

# Function to convert degrees to radians
def degrees_to_radians(degrees):
    return degrees * math.pi / 180

# Function to convert radians to degrees
def radians_to_degrees(radians):
    return radians * 180 / math.pi


def calculate_battery_level():
	"""" Calculating Battery Level """
	battery = bus.read_i2c_block_data(MOTOR_ADDR, ADC_BAT_ADDR)
	battery_level = battery[0] + (battery[1] << 8)
	if battery_level > 1000:
		battery_level /= 1000
	else:
		battery_level /= 100
	return battery_level

def calculate_magic_number():
	vcc = 7.38
	
	battery_level = calculate_battery_level()
	
	battery_level_normalized = ((vcc - battery_level) / vcc) * (10 ** -3) # Normalizing battery level values in range 0-0.001
	
	camera_fov = 120
	
	if image_size == 256 and camera_fov == 96:
		magic_number = 0.0028306784
		return magic_number + battery_level_normalized
	
	# All of the calculations below are explained in details in the presentation
	angle_in_radian = degrees_to_radians(camera_fov)
	
	theta = radians_to_degrees(math.atan( (math.sqrt(1 + math.cos(angle_in_radian) ) * image_size) / 
	                                      (math.sqrt(1 - math.cos(angle_in_radian)) * (image_size - 2) ) ))
	                                      
	#beta represents the angle we need to rotate so we move exactly one pixel.
	beta = theta - (90 - (camera_fov / 2) )
		
	# this is a macnum wheel, so the calculations are a bit different.
	wheel_radius = 4.85
	wheel_half_circumference = (2 * math.pi * wheel_radius) / 2
	
	chasis_width = 25.6
	chasis_length = 29.7
	
	diameter_of_chasis_rotation_circle = math.sqrt( chasis_width ** 2 + chasis_length ** 2 )
	chasis_rotation_circle_radius = diameter_of_chasis_rotation_circle / 2
	
	chasis_rotation_circle_circumference = 2 * math.pi * chasis_rotation_circle_radius
	
	degrees_rotated_in_full_wheel_rotation = (wheel_half_circumference / chasis_rotation_circle_circumference) * 360 + 45
	
	delay_time_for_full_rotation = 1.143 # if speed is 50
	
	delay_time_for_one_pixel_movement = (beta / degrees_rotated_in_full_wheel_rotation) * 1.143 # aka **magic_number**
	
	return delay_time_for_one_pixel_movement + battery_level_normalized
	
def rotate_right():
      bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_PWM_ADDR,pwm1)

def rotate(offset, direction):
	magic_number = 0.0028306784
	delay = float(magic_number * offset)
	
	if offset >= 0:
		if direction == 'right':
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[-50, 50, -50,50])
		else:
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[50, -50, 50, -50])
		sleep(delay)
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,stop)
	else:
		if direction == 'right':
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[20, 20, 20,20])
		else:
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_left)
	
	print('rotating', offset, 'pixels to', direction)

def move_robot(direction, movement_time = -1):
	if direction == 'forward':
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,move_forward)
	else:
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,move_backward)
		
	if movement_time >= 0:
		sleep(movement_time)
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,stop)


def main():
	#initial_pos()
	Encode = struct.unpack('iiii',bytes(bus.read_i2c_block_data(MOTOR_ADDR, MOTOR_ENCODER_TOTAL_ADDR,16)))
	magic_number = calculate_magic_number()
	print(magic_number)
	print(getServoPos(1))
	initial_pos(wait = True)
	#put_cup()  
	#rotate(5, 'right')
	#calculate_magic_number()
	#bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[50, -50, 50, -50])
	#bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[-50, 50, -50, 50])
	#sleep(0.5)
	#bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,[0, 0, 0, 0])
	reach_for_cup(0.00, 0.0, 0.0)
	grab_cup()
	put_cup()
	#initial_pos()
	#sleep(2)
	#move_robot('forward', 0.2)
	#reach_for_cup(0.05, 0.5, 0.5)
	#pour_cup()    
	#turn_off_servos()
   
          

if __name__ == "__main__":
    Motor_Init()
    main()
