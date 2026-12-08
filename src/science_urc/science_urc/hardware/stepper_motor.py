"""
Stepper motor driver for a STEP/DIR driver board (Pololu A4988 carrier) on the Science Pi

Wiring defaults (BCM numbering):
- GPIO 20 (pin 38) -- STEP
- GPIO 21 (pin 40) -- DIR
- GPIO 16 (pin 36) -- EN (LOW = driver on, HIGH = coils off)
"""

# ---------------------------------
# Imports
# ---------------------------------

# Step timing
import threading
import time


# ---------------------------------
# Constants
# ---------------------------------

# Pins (BCM numbering, unused by the rest of science_urc)
DEFAULT_STEP_PIN = 20
DEFAULT_DIR_PIN = 21
DEFAULT_ENABLE_PIN = 16

# Motion
DEFAULT_STEPS_PER_REVOLUTION = 200  # 1.8 deg motor, full step (MS1-3 unconnected)
STEP_PULSE_US = 10  # A4988 needs at least 1 us high on STEP
DIR_SETUP_S = 0.001  # Letting DIR settle before the first step (A4988 needs 200 ns)
MAX_STEPS_PER_MOVE = 100000  # Refusing anything bigger (likely a typo, not a real move)


# ---------------------------------
# StepperMotor
# ---------------------------------

class StepperMotor:
    """
    One stepper motor behind a STEP/DIR driver, moved by relative step counts

    - Moves run on a background thread (ROS callbacks never block)
    - Position counted in steps from the startup position (no homing)
    - Steps paced in software, each pulse timed by pigpio's gpio_trigger
    - No pigpio waves (MotorController calls wave_clear() for every pigpio client)
    """

    def __init__(self, stepPin=DEFAULT_STEP_PIN, dirPin=DEFAULT_DIR_PIN,
                 enablePin=DEFAULT_ENABLE_PIN, stepsPerRevolution=DEFAULT_STEPS_PER_REVOLUTION,
                 disableWhenIdle=True, pi=None):
        """
        Connect to pigpio and set the driver pins to a safe idle state

        Args:
            stepPin: BCM pin wired to the driver's STEP input
            dirPin: BCM pin wired to the driver's DIR input
            enablePin: BCM pin wired to EN, or None if EN is left unconnected (driver always on)
            stepsPerRevolution: Steps per output shaft turn (200 full step, x microstep factor)
            disableWhenIdle: Turning the coils off between moves (cooler, but no holding torque)
            pi: Existing pigpio connection (tests pass a fake one)

        Raises:
            RuntimeError: If the pigpio daemon isn't running
        """
        self.ownsConnection = (pi is None)

        if (pi is None):
            import pigpio  # Only needed on the real Pi

            pi = pigpio.pi()
            if (not pi.connected):
                pi.stop()
                raise RuntimeError("Cannot connect to pigpio daemon. Start it with: sudo pigpiod")

        self.pi = pi
        self.stepPin = stepPin
        self.dirPin = dirPin
        self.enablePin = enablePin
        self.stepsPerRevolution = stepsPerRevolution
        self.disableWhenIdle = disableWhenIdle

        self.positionSteps = 0
        self.moveThread = None
        self.stopRequested = threading.Event()
        self.positionLock = threading.Lock()  # Position is written by the move thread, read by ROS

        # Starting with STEP low and the coils off (nothing moves until the first command)
        self.setPinOutputs()
        self.setDriverEnabled(False)

    def setPinOutputs(self):
        """Configure STEP, DIR and EN as outputs, all low"""
        pins = [self.stepPin, self.dirPin]
        if (self.enablePin is not None):
            pins.append(self.enablePin)

        for pin in pins:
            self.pi.set_mode(pin, 1)  # 1 = pigpio.OUTPUT
            self.pi.write(pin, 0)

    def setDriverEnabled(self, enabled):
        """
        Turn the driver's coil current on or off

        Args:
            enabled: True to power the coils (holding torque), False to let the shaft spin freely
        """
        if (self.enablePin is None):
            return

        # EN is active low on the A4988
        if (enabled):
            self.pi.write(self.enablePin, 0)
        else:
            self.pi.write(self.enablePin, 1)

    def isMoving(self):
        """
        Check whether a move is still running

        Returns:
            True while the move thread is stepping
        """
        return (self.moveThread is not None and self.moveThread.is_alive())

    def getPositionSteps(self):
        """
        Read the current position

        Returns:
            Steps from the startup position (positive = DIR high)
        """
        with self.positionLock:
            return self.positionSteps

    def startMove(self, steps, stepsPerSecond):
        """
        Start a relative move on a background thread and return immediately

        Args:
            steps: Steps to move (sign picks the direction, 0 does nothing)
            stepsPerSecond: Step rate, must be above 0

        Raises:
            ValueError: If the move is too big, the rate isn't positive, or a move is running
        """
        if (abs(steps) > MAX_STEPS_PER_MOVE):
            raise ValueError(f"Move of {steps} steps is over the {MAX_STEPS_PER_MOVE}-step limit")
        if (stepsPerSecond <= 0):
            raise ValueError(f"Step rate must be above 0 (got {stepsPerSecond})")
        if (self.isMoving()):
            raise ValueError("Motor is already moving (stop it first)")
        if (steps == 0):
            return

        self.stopRequested.clear()
        self.moveThread = threading.Thread(target=self.runMove, args=(steps, stepsPerSecond),
                                           daemon=True)
        self.moveThread.start()

    def runMove(self, steps, stepsPerSecond):
        """
        Step the motor (runs on the move thread)

        Args:
            steps: Steps to move (sign picks the direction)
            stepsPerSecond: Step rate

        Steps:
            1. Setting DIR and turning the coils on
            2. Pulsing STEP once per period until done or stopped
            3. Turning the coils off again if disableWhenIdle is set
        """
        if (steps > 0):
            direction = 1
        else:
            direction = -1
        stepPeriod = 1.0 / stepsPerSecond

        if (direction > 0):
            self.pi.write(self.dirPin, 1)
        else:
            self.pi.write(self.dirPin, 0)
        self.setDriverEnabled(True)
        time.sleep(DIR_SETUP_S)

        # Pacing from the start time (average rate stays right even when one sleep runs long)
        startTime = time.perf_counter()
        for stepNumber in range(abs(steps)):
            if (self.stopRequested.is_set()):
                break

            self.pulseStep()
            with self.positionLock:
                self.positionSteps = self.positionSteps + direction

            nextStepTime = startTime + (stepNumber + 1) * stepPeriod
            waitTime = nextStepTime - time.perf_counter()
            if (waitTime > 0):
                time.sleep(waitTime)

        if (self.disableWhenIdle):
            self.setDriverEnabled(False)

    def pulseStep(self):
        """Send one STEP pulse (pigpio times the pulse width itself)"""
        self.pi.gpio_trigger(self.stepPin, STEP_PULSE_US, 1)

    def stop(self):
        """Stop a running move after its current step and wait for the move thread to end"""
        self.stopRequested.set()
        if (self.moveThread is not None):
            self.moveThread.join(timeout=1.0)
        self.moveThread = None

    def close(self):
        """Stop any move, turn the coils off, and release pigpio"""
        self.stop()
        self.setDriverEnabled(False)
        self.pi.write(self.stepPin, 0)

        if (self.ownsConnection):
            self.pi.stop()