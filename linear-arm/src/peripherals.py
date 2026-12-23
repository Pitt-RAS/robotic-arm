"""
Classes for Servo, Rail, Encoder and LimitSwitch

Setup (Pi 4):
    sudo apt install pigpio python3-pigpio
    sudo systemctl enable --now pigpiod      # the daemon must be running

Call close() once at the end of your program.
"""
import threading
import time
import pigpio

pi = pigpio.pi()
if not pi.connected:
    raise RuntimeError("Can't reach pigpiod. Start it with: sudo systemctl start pigpiod")


def close():
    pi.stop()


class Servo:
    """Hardware-PWM servo. Use BCM 12, 13, 18 or 19 (12/18 share a channel, 13/19 share a channel)."""

    def __init__(self, pin, min_angle=0, max_angle=180, hold_time=None, deadband=1):
        """
        hold_time: seconds to keep pulses after a move, then release (servo goes limp).
                   None = hold position forever (hardware PWM is jitter-free, so this is fine).
        deadband:  ignore moves smaller than this many degrees.
        """
        self.pin = pin
        self.min_angle = min_angle
        self.max_angle = max_angle
        self.hold_time = hold_time
        self.deadband = deadband
        self.angle = None
        self._timer = None
        self._lock = threading.Lock()

    def _release(self):
        with self._lock:
            pi.hardware_PWM(self.pin, 0, 0)
            self.angle = None   # next command always re-sends

    def set_angle(self, angle):
        """Non-blocking."""
        angle = max(self.min_angle, min(self.max_angle, angle))
        with self._lock:
            if self.angle is not None and abs(angle - self.angle) < self.deadband:
                return
            self.angle = angle
            duty_ppm = int((angle / 18 + 2) * 10000)   # same 2%-12% mapping as before, in parts per million
            pi.hardware_PWM(self.pin, 50, duty_ppm)

            if self._timer is not None:
                self._timer.cancel()
            if self.hold_time is not None:
                self._timer = threading.Timer(self.hold_time, self._release)
                self._timer.daemon = True
                self._timer.start()

    def reset(self):
        self.set_angle(self.min_angle)

    def stop(self):
        with self._lock:
            if self._timer is not None:
                self._timer.cancel()
            pi.hardware_PWM(self.pin, 0, 0)


class Rail:
    """DC motor on a TB6612FNG channel. Speed is 0-100."""

    def __init__(self, pwm, in1, in2, stby, freq=1000):
        self.pwm = pwm
        self.in1 = in1
        self.in2 = in2
        self.stby = stby
        for pin in (pwm, in1, in2, stby):
            pi.set_mode(pin, pigpio.OUTPUT)
        pi.set_PWM_range(pwm, 100)          # duty cycle is then a plain 0-100
        pi.set_PWM_frequency(pwm, freq)
        pi.set_PWM_dutycycle(pwm, 0)
        pi.write(stby, 1)                   # HIGH = driver enabled

    def _drive(self, in1, in2, speed):
        speed = max(0, min(100, speed))
        pi.write(self.in1, in1)
        pi.write(self.in2, in2)
        pi.set_PWM_dutycycle(self.pwm, int(speed))

    def forward(self, speed=100):
        self._drive(0, 1, speed)

    def backward(self, speed=100):
        self._drive(1, 0, speed)

    def stop(self):
        """Coast to a stop."""
        self._drive(0, 0, 0)

    def brake(self):
        """Short brake."""
        self._drive(1, 1, 100)

    def sleep(self):
        """Standby (lowest power)."""
        self.stop()
        pi.write(self.stby, 0)

    def cleanup(self):
        self.stop()
        pi.write(self.stby, 0)


class LimitSwitch:
    """Active-low switch (pin -> switch -> ground), same API as gpiozero's Button."""

    def __init__(self, pin, debounce_us=10000):
        self.pin = pin
        self.when_pressed = None
        pi.set_mode(pin, pigpio.INPUT)
        pi.set_pull_up_down(pin, pigpio.PUD_UP)
        pi.set_glitch_filter(pin, debounce_us)   # ignore changes shorter than this
        self._cb = pi.callback(pin, pigpio.FALLING_EDGE, self._on_press)

    @property
    def is_pressed(self):
        return pi.read(self.pin) == 0

    def wait_for_press(self, timeout=None):
        """Block until pressed. Returns True if pressed, False on timeout."""
        start = time.time()
        while not self.is_pressed:
            if timeout is not None and time.time() - start > timeout:
                return False
            time.sleep(0.005)
        return True

    def _on_press(self, gpio, level, tick):
        if self.when_pressed is not None:
            self.when_pressed()


class Encoder:
    """Quadrature encoder. Counts every edge on A and B (4 counts per cycle)."""

    _TABLE = {
        (0b00, 0b01): 1, (0b01, 0b11): 1, (0b11, 0b10): 1, (0b10, 0b00): 1,
        (0b00, 0b10): -1, (0b10, 0b11): -1, (0b11, 0b01): -1, (0b01, 0b00): -1,
    }

    def __init__(self, pin_a, pin_b, glitch_us=50):
        self.pin_a = pin_a
        self.pin_b = pin_b
        self.steps = 0
        for pin in (pin_a, pin_b):
            pi.set_mode(pin, pigpio.INPUT)
            pi.set_pull_up_down(pin, pigpio.PUD_UP)
            pi.set_glitch_filter(pin, glitch_us)
        self._a = pi.read(pin_a)
        self._b = pi.read(pin_b)
        self._state = (self._a << 1) | self._b
        self._cbs = [
            pi.callback(pin_a, pigpio.EITHER_EDGE, self._update),
            pi.callback(pin_b, pigpio.EITHER_EDGE, self._update),
        ]

    def _update(self, gpio, level, tick):
        if level == 2:      # watchdog timeout, not an edge
            return
        if gpio == self.pin_a:
            self._a = level
        else:
            self._b = level
        new = (self._a << 1) | self._b
        self.steps += self._TABLE.get((self._state, new), 0)
        self._state = new
