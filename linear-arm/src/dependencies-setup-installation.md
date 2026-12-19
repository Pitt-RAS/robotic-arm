# Raspberry Pi Setup
Raspberry Pi 4 Model B module is built into linear arm chassis, with wire ports for access. Pi was flashed using Raspberry Pi Imager with `Raspberry Pi OS (64-bit)`.

# Python Setup/Dependencies
Virtual Environment is used for all Python library installations & code environments.

Python 3.11 is **REQUIRED** to run these scripts -- certain CV2 Mediapipe Hands functions are not available in later versions.

**Required Libraries**:

- OpenCV (`opencv-python`, imported as `cv2`)
- MediaPipe (`mediapipe`) version 0.10.18
- NumPy (`numpy`)
- GPIO Zero (`gpiozero`)
- pigpio (`pigpio`; install the Raspberry Pi package with `sudo apt install pigpio python3-pigpio`)

**FIX IN NEXT PUSH**: Remove all gpiozero dependencies; everything except the encoder uses pigpio-based peripherals.py library, which is a weird exception

The scripts also use Python's standard-library modules `math`, `threading`, and `time`, plus the local `peripherals.py` module. These do not need separate Python package installations.

**Notes**:
- Pigpio daemon must be running for script to function. Activate the daemon with:
```bash
sudo systemctl start pigpiod & sudo systemctl enable pigpiod
```


# Code Structure
- `lineararm.py`: Main python script. Runs Mediapipe Hands loop, opens camera view, sends commands to motors based on visual input. Calls `peripherals.py`.
- `peripherals.py`: Custom peripherals library for the linear arm project. Contains, servo, dc motor, limit switch, and encoder classes. Pigpio-based.
- `test.py`: General test script used in development, not necessary to run the arm. Calls `peripherals.py`.

# Automatic Boot-Up Setup
Hand-following script `lineararm.py` starts automatically when the arm is powered on. This is configured using the built-in Lightweight Wayland Compositor (labwc).

1. The included bash script, `lineararm.sh`, is configured to:
    - Properly start the pigpio daemon
    - Manage the display window, `cd` into the project folder, start the venv, and call the main `lineararm.py` script. The bash script should be located in `/home/<user>`

2. The labwc autostart file must be configured to call the bash script:
    
    Located in `/home/<user>/.config/labwc/autostart`                    
    ```bash
    # Start hand-following script on startup
    /home/ras/lineararm.sh &
    ```
3. The permissions of `lineararm.sh` must be modified to make it executable:
    ```bash
    chmod +x /home/<user>/lineararm.sh
    ```
**Please contact asr195@pitt.edu to report errors or give suggestions for this document**