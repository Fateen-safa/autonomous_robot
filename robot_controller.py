import xarm
from time import sleep
import configparser
from arm_controller import reach_for_cup, grab_cup, pour_cup, put_cup, initial_pos
from multiprocessing.shared_memory import SharedMemory
import struct
import smbus
import sys

config = configparser.ConfigParser()

config.read('config.ini')

vcc = int(config.get('General', 'vcc_voltage'))
shared_memory_name = str(config.get('General', 'shared_memory_name'))

shared_mem = SharedMemory(name=shared_memory_name)

image_size = int(config.get('Camera', 'image_size')) # Height = width
camera_fov = int(config.get('Camera', 'camera_fov'))

if image_size > 320:
	image_size = 320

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

MOTOR_TYPE_JGB37_520_12V_110RPM = 3 #Magnetic ring rotates 44 pulses per revolution, reduction ratio: 90, default


#Motor type and encoder direction polarity
MotorType = MOTOR_TYPE_JGB37_520_12V_110RPM
MotorEncoderPolarity = 0

bus = smbus.SMBus(I2C_BUS)

move_forward = [15, -15, -15, 15]
move_backward = [-15, 15, 15, -15]
rotate_right = [-50, 50, -50, 50]
rotate_left = [50, -50, 50, -50]
stop = [0, 0, 0, 0]

rotate_look_right = [-10, 10, -10, 10]
rotate_look_left = [10, -10, 10, -10]

x_center_of_cup_previous = -1

cup_not_detected_counter = 0

automation_state = 0

def initial_motor(): #initialize motor
    bus.write_byte_data(MOTOR_ADDR, MOTOR_TYPE_ADDR, MotorType)  #Set the motor type``
    sleep(0.5)
    bus.write_byte_data(MOTOR_ADDR, MOTOR_ENCODER_POLARITY_ADDR, MotorEncoderPolarity)  #Set the polarity of the encoder

initial_pos()
initial_motor()

def request_report(size):
	if size > 255 and size < 0:
		return
	shared_mem.buf[1] = size
	shared_mem.buf[0] = 1
	while True:
		if shared_mem.buf[2] == 1:
			shared_mem.buf[2] = 0
			return

def look_for_cup(direction = 'right'):
	if direction == 'left':
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_look_left)
	else:
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_look_right)

def stop_robot():
	bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,stop)

"""
   movement_time is a parameter that indicates how much time we want this movement to last, movement time of a negative number means we want to move indefinitely.
   direction is a parameter that indicates the direction we want to move in(i.e. forward, backward, right or left).
"""
def move_robot(direction, movement_time = -1):
	if direction == 'forward':
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,move_forward)
	else:
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,move_backward)
		
	if movement_time >= 0:
		sleep(movement_time)
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,stop)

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
	
	battery_level = calculate_battery_level()
	
	battery_level_normalized = ((vcc - battery_level) / vcc) * (10 ** -3) # Normalizing battery level values in range 0-0.001
	
	# image_size = 256 and camera_fov = 96 is the default configurations and I already calculated the magic number for it, no need to waste time calculating it.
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

magic_number = calculate_magic_number()

"""
  offset: offset is a parameter that represents how many pixels we want to roughly rotate. if offset is negative, it means rotate indefinitely.
  direction: direction is a parameter that represents that direction in which we want to rotate to(i.e. right or left)
"""
def rotate(offset, direction):
	global magic_number
	delay = float(magic_number * offset)
	
	if offset >= 0:
		if direction == 'right':
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_right)
		else:
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_left)
		sleep(delay)
		bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,stop)
	else:
		if direction == 'right':
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_right)
		else:
			bus.write_i2c_block_data(MOTOR_ADDR, MOTOR_FIXED_SPEED_ADDR,rotate_left)
	
	print('rotating', offset, 'pixels to', direction)

try:
	direction_to_look = 'right'
	while True:
		
		cups_detected = 0
		red_cups = 0
		non_red_cups = 0
		if automation_state == 0 or automation_state == 3:
			look_for_cup(direction_to_look)
			request_report(10)
			for i in range(10):
				cup_detected = shared_mem.buf[i * 11 + 3]
				cup_color = shared_mem.buf[i * 11 + 5]
				if cup_detected == 1:
					cups_detected += 1
					if cup_color == 1:
						red_cups += 1
					else:
						non_red_cups += 1
						
			if cups_detected > 6 and non_red_cups > 6 and automation_state == 0:
				stop_robot()
				automation_state = 1
			elif cups_detected > 6 and red_cups > 6 and automation_state == 3:
				stop_robot()
				automation_state = 4
		
		# Centering the cup 
		if automation_state == 1 or automation_state == 4:
			request_report(1)
			
			x_center_of_cup = shared_mem.buf[4]
			cup_detected = shared_mem.buf[3]
			print(x_center_of_cup)
			
			# Center is image_size/2 ( image is image_size x image_size pixels), we want the cup to be in the center of the image so we can approach it.
			x_center_of_image = image_size // 2
			tolerance = 5	
			
			if x_center_of_cup == x_center_of_cup_previous and cup_detected == 0:
				print('Lost cup, rotating back to where it was.')
				
				#if we lost the cup while trying to rotate to left to center it, it means we have to rotate right to find it, and vice versa.
				if x_center_of_cup < x_center_of_image:
					direction_to_look = 'right'
				elif x_center_of_cup > x_center_of_image:
					direction_to_look = 'left'
					
				"""
				  if we are in automation state 1, it means we have to look for the white/green cup, so we switch back to automation state 0, but if we were in automation state 4
				  it means we were looking for the red cup, so we have to switch to automation state 3.   
				"""
				if automation_state == 1:
					automation_state = 0
				else:
					automation_state = 3
				continue
			print(x_center_of_cup, x_center_of_image)
			if x_center_of_cup < x_center_of_image - tolerance:
				offset = x_center_of_image - x_center_of_cup
				rotate(offset, 'left')
				sleep(1.5)
			elif x_center_of_cup > x_center_of_image + tolerance: 
				offset = x_center_of_cup - x_center_of_image	
				rotate(offset, 'right')
				sleep(1.5)
			elif automation_state == 1:
				print('now approach')
				automation_state = 2
			else:
				# automation_state = 4 if we reach this condition
				automation_state = 5
			x_center_of_cup_previous = x_center_of_cup
			
		if automation_state == 2 or automation_state == 5:
			request_report(1)
			
			cup_relative_size = struct.unpack('d', shared_mem.buf[6:14])[0]
			tolerance = 0.01
			print(cup_relative_size, cup_relative_size - tolerance)
			
			cup_detected = shared_mem.buf[3] 
			
			if cup_detected == 0:
				cup_not_detected_counter += 1
			
			if cup_not_detected_counter == 2:
				print('lost cup, looking for it again.')
				if automation_state == 2:
					automation_state = 1
				else:
					automation_state = 4
				
				cup_not_detected_counter = 0
				
			if automation_state == 2:
				cup_grab_relative_size = 0.17
			else:
				cup_grab_relative_size = 0.31
			if cup_relative_size > cup_grab_relative_size - tolerance and cup_relative_size < cup_grab_relative_size + tolerance:
				if automation_state == 2:
					stop_robot()
					"""TO-DO: Grab the cup and move a bit backward"""
					grab_cup_ready = False
					x_center_of_cup = shared_mem.buf[4]
					x_center_of_image = image_size // 2
					tolerance = 5
					print(x_center_of_cup, x_center_of_image)
					if  x_center_of_cup < x_center_of_image - tolerance:
						offset = x_center_of_image - x_center_of_cup
						rotate(offset, 'left')
						sleep(0.5)
					elif x_center_of_cup > x_center_of_image + tolerance:
						offset = x_center_of_cup - x_center_of_image
						rotate(offset, 'right')
						sleep(0.5)
					else:
						grab_cup_ready = True
					if grab_cup_ready:
						reach_for_cup(0.0, 0.0, 0.0)
						sleep(1)
						move_robot('forward', 0.7) 
						grab_cup()
						move_robot('backward', 0.3)
						automation_state = 3
				else:
					#automation_state = 5 if we reach this condition
					"""TO-DO: Pour cup and put it back and move a bit backwards"""
					pour_cup()
					sleep(7)
					rotate(100, 'left')
					put_cup()
					move_robot('backward', movement_time = 1)
					initial_pos()
					automation_state = -1
			elif cup_relative_size < cup_grab_relative_size  - tolerance:
				movement_t = (1 - (cup_relative_size/cup_grab_relative_size)) * 2
				move_robot('forward', movement_t)
				sleep(0.4)
			else:
				movement_t = ((cup_relative_size - cup_grab_relative_size) / (1 - cup_grab_relative_size)) * 2
				move_robot('backward', movement_t)
				sleep(0.4)
finally:
	shared_mem.close()	
	shared_mem.unlink()
