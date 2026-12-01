#!/usr/bin/env python3
import argparse
import time
import Jetson.GPIO as GPIO

# open terminal and run the following command to activate the virtual environment
# source ~/jetson-gpio-env/bin/activate

# Ball dropper 1 maps to Pin 31
# Ball dropper 2 maps to Pin 32
DROPPER_PINS = {
    1: 31,
    2: 32,
}

# Duration to pulse the solenoid - increase if not releasing
PULSE_DURATION = 0.2


def setup_gpio():
  GPIO.setmode(GPIO.BOARD)
  for pin in DROPPER_PINS.values():
    # Set pins as output and initialize them to LOW
    GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)


def drop_ball(dropper_id):
  # Activate both droppers
  if dropper_id == 3:
    pins = list(DROPPER_PINS.values()) # both pins
    print(f"Activating both ball droppers 1 and 2 (pin(s) {pins})...")
  # Activate a specific dropper
  elif dropper_id in DROPPER_PINS:
    pins = [DROPPER_PINS[dropper_id]]
    print(f"Activating ball dropper {dropper_id} (pin {pins})...")
  else:
    print(f"Error: Invalid dropper ID {dropper_id}. Choose 1, 2, or 3 (both).")
    return

  try:
    # Pulse solenoid to activate ball dropper
    for pin in pins:
      GPIO.output(pin, GPIO.HIGH)
    time.sleep(PULSE_DURATION)
  finally:
    # Ensure the relay turns off immediately after the pulse
    for pin in pins:
      GPIO.output(pin, GPIO.LOW)
    print(f"Ball dropper {dropper_id} activation complete.")


def main():
  parser = argparse.ArgumentParser(
      description="Activate ball dropper 1, 2 or 3 (both)."
  )
  parser.add_argument(
      "dropper",
      type=int,
      choices=[1, 2, 3],
      help="ID of the ball dropper to activate (1, 2, 3 (both))",
  )

  args = parser.parse_args()

  try:
    setup_gpio()
    drop_ball(args.dropper)
  finally:
    # Clean up GPIO settings on exit
    GPIO.cleanup()


if __name__ == "__main__":
  main()