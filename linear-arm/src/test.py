import peripherals as periph
from time import sleep

PINS = {
  "ENC_A": 22,
  "ENC_B": 27,
  "MIN_LIMIT": 26,
  "MAX_LIMIT": 20,
  "RAIL_PWM": 25,
  "RAIL_VCC": 5,
  "RAIL_IN1": 7,
  "RAIL_IN2": 8,
  "RAIL_STBY": 16,
  "GRIPPER": 13,
  "WRIST": 12,
}

gripper = periph.Servo(PINS["GRIPPER"])
wrist = periph.Servo(PINS["WRIST"], min_angle=60, max_angle=135)
rail = periph.Rail(pwm=PINS["RAIL_PWM"], in1=PINS["RAIL_IN1"], in2=PINS["RAIL_IN2"], stby=PINS["RAIL_STBY"])

while True:
	cmd = input("Enter text (or 'q' to stop): ")
	if cmd == "q":
		break
	elif int(cmd) > 180 or int(cmd) < 0:
		print("Angle outside range")
		continue
	else:
		wrist.set_angle(int(cmd))
		print("Angle set to " + cmd)


while False:
	cmd = input("Enter l or r (or 'q' to stop): ")
	if cmd == "q":
		break
	elif cmd == "l":
		rail.backward()
		sleep(0.3)
		rail.stop()
		print("Moving left")
	elif cmd == "r":
		rail.forward()
		sleep(0.3)
		rail.stop()
		print("Moving right")
	else:
		pass
