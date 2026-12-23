### CV Imports + setup!
import cv2
import mediapipe as mp
from math import sqrt
import numpy as np
mp_drawing = mp.solutions.drawing_utils
mp_drawing_styles = mp.solutions.drawing_styles
mp_hands = mp.solutions.hands

### GPIO Imports + setup!
from gpiozero import Button, RotaryEncoder
from time import sleep

import peripherals as periph

### Pin map (BCM numbering) - every pin must be unique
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

# Refuse to start if two things are assigned to the same pin
_seen = {}
for _name, _pin in PINS.items():
  _seen.setdefault(_pin, []).append(_name)
_dupes = {pin: names for pin, names in _seen.items() if len(names) > 1}
if _dupes:
  raise RuntimeError("Pin conflicts, fix PINS above: " + str(_dupes))

# Encoder setup
encoder = RotaryEncoder(PINS["ENC_A"], PINS["ENC_B"], max_steps=0)  # max_steps=0 disables internal clamping

# Limit switch setup
minLimit = periph.LimitSwitch(PINS["MIN_LIMIT"])  # Lower limit switch
maxLimit = periph.LimitSwitch(PINS["MAX_LIMIT"])  # Upper limit switch

# Motor setup (custom libraries)
gripper = periph.Servo(PINS["GRIPPER"])
wrist = periph.Servo(PINS["WRIST"], min_angle=60, max_angle=135, deadband=1)
rail = periph.Rail(pwm=PINS["RAIL_PWM"], in1=PINS["RAIL_IN1"], in2=PINS["RAIL_IN2"], stby=PINS["RAIL_STBY"])

### Variables
RAIL_MAX = None   # Rail length in encoder steps, measured during homing
MARGIN = 15       # Stay this many steps away from the switches
DEADBAND = 5     # Change threshold to update rail position
MIN_SPEED = 30    # Minimum rail duty cycle (%) to overcome static friction

### Utility functions!

# Takes in the position values from the CV loop and returns them in an indexable array
def write_commands(percent_open, wrist_x, wrist_y):
  cmds = []

  percent_open = 1 if percent_open > 1 else (0 if percent_open < 0 else percent_open)
  wrist_x = 1 if wrist_x > 1 else (0 if wrist_x < 0 else wrist_x)
  wrist_y = 1 if wrist_y > 1 else (0 if wrist_y < 0 else wrist_y)
  
  cmd_gripper = int((percent_open*218)-38)
  cmds.append(cmd_gripper)

  cmd_wrist = int((35+wrist_y*100))
  cmds.append(cmd_wrist)

  cmd_rail = int(-(wrist_x*RAIL_MAX - RAIL_MAX))
  cmds.append(cmd_rail)

  return cmds

# Procedure when min limit is hit during operation
def hitMin():
  rail.stop()
  encoder.steps = 0          # re-sync the count at a known position

# Procedure when max limit is hit during operation
def hitMax():
  rail.stop()
  encoder.steps = RAIL_MAX   # re-sync the count at a known position

# Moves the linear rail motor (target is in encoder steps)
def move_rail(target):
  target = max(MARGIN, min(RAIL_MAX - MARGIN, target))
  error = target - encoder.steps
  if abs(error) <= DEADBAND:
    rail.stop()
    return
  # Never drive further into a pressed switch (moving away is still allowed)
  if (error > 0 and maxLimit.is_pressed) or (error < 0 and minLimit.is_pressed):
    rail.stop()
    return
  speed = max(MIN_SPEED, min(100, abs(error) / RAIL_MAX * 100))  # Rail library takes 0-100
  if error > 0:
    rail.forward(speed)
  else:
    rail.backward(speed)

# Moves the wrist servo (blocks ~1s per call, see note in the CV loop)
def move_wrist(angle):
  wrist.set_angle(angle)

# Moves the gripper servo (blocks ~1s per call, see note in the CV loop)
def move_gripper(angle):
  gripper.set_angle(angle)

# Stops everything and releases the GPIO pins
def shutdown():
  for action in (rail.stop, rail.sleep, wrist.stop):  # wrist.stop() also calls GPIO.cleanup()
    try:
      action()
    except Exception as e:
      print("Shutdown warning:", e)

### STARTUP SEQUENCE
try:
  # Zero + measure the rail
  rail.backward(50)
  if not minLimit.wait_for_press(timeout=5):
    rail.stop()
    raise RuntimeError("Min limit never triggered, check the wiring")
  rail.stop()
  encoder.steps = 0
  print("Min-homed, encoder zeroed")
  sleep(0.3)

  rail.forward(50)
  if not maxLimit.wait_for_press(timeout=5):
    rail.stop()
    raise RuntimeError("Max limit never triggered, check the wiring")
  rail.stop()
  RAIL_MAX = encoder.steps
  print("Measured rail length:", RAIL_MAX)
  if RAIL_MAX <= 2 * MARGIN:
    raise RuntimeError("Rail length looks wrong, check encoder wiring/direction")

  # Attach limit callbacks only after homing so they don't fire mid-homing
  minLimit.when_pressed = hitMin
  maxLimit.when_pressed = hitMax

  # Test wrist servo (set_angle already waits 1s per move)
  wrist.set_angle(135)
  sleep(0.8)
  wrist.set_angle(120)
  sleep(0.8)
  wrist.set_angle(90)
  sleep(0.8)
  wrist.set_angle(60)
  sleep(0.8)

  gripper.set_angle(0)
  sleep(0.3)
  gripper.set_angle(180)
  sleep(0.3)
  gripper.set_angle(0)

  ### Main webcam input/CV loop
  cap = cv2.VideoCapture(0)

  with mp_hands.Hands(
      model_complexity=0,
      min_detection_confidence=0.5,
      min_tracking_confidence=0.5,
      max_num_hands=1) as hands:
    while cap.isOpened():
      success, image = cap.read()
      if not success:
        print("Ignoring empty camera frame.")
        # If loading a video, use 'break' instead of 'continue'.
        continue

      # To improve performance, optionally mark the image as not writeable to
      # pass by reference.
      image.flags.writeable = False
      image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
      results = hands.process(image)

      # Draw the hand annotations on the image.
      image.flags.writeable = True
      image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
      if results.multi_hand_landmarks:
        for hand_landmarks in results.multi_hand_landmarks:
          tipWristX = abs(hand_landmarks.landmark[9].x-hand_landmarks.landmark[12].x)
          tipWristY = np.clip(hand_landmarks.landmark[9].y-hand_landmarks.landmark[12].y, 0, None)
          tipWrist = sqrt(tipWristX**2 + tipWristY**2)
          print(tipWrist)
          if tipWrist > 0.1:
            percentOpen = 1
          elif tipWrist <= 0.1 and tipWrist >= 0.07:
            percentOpen = 0.5
          else:
            percentOpen = 0.0
          wristX = hand_landmarks.landmark[0].x   # left/right -> rail
          wristY = hand_landmarks.landmark[0].y   # up/down -> wrist servo

          cmds = write_commands(percentOpen, wristX, wristY)
          # NOTE: set_angle() sleeps 1s, so enabling these will stall the CV loop
          # until the servo library is made non-blocking.
          move_gripper(cmds[0])
          move_wrist(cmds[1])
          move_rail(cmds[2])

          mp_drawing.draw_landmarks(
              image,
              hand_landmarks,
              mp_hands.HAND_CONNECTIONS,
              mp_drawing_styles.get_default_hand_landmarks_style(),
              mp_drawing_styles.get_default_hand_connections_style())
      else:
        rail.stop()  # No hand in frame: don't keep running on the last command

      # Flip the image horizontally for a selfie-view display.
      cv2.imshow('MediaPipe Hands', cv2.flip(image, 1))
      if cv2.waitKey(5) & 0xFF == 27:
        break
  cap.release()
  cv2.destroyAllWindows()

finally:
  shutdown()
