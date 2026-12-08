"""
ROS 2 node for one stepper motor on the Science Pi (A4988 STEP/DIR driver)

Runs on: the Science Raspberry Pi
Launched by: science_urc/launch/science_launch.py, or alone with launchScript.sh stepper_node

Subscribes to (<name> is the stepper_name parameter, default "stepper"):
- /science/<name>/move_steps (std_msgs/Int32) -- Relative move in steps (sign = direction)
- /science/<name>/move_degrees (std_msgs/Float32) -- Relative move in output shaft degrees
- /science/<name>/stop (std_msgs/Empty) -- Stops the current move after its current step

Publishes at 5 Hz:
- /science/<name>/position_steps (std_msgs/Int32) -- Steps from the startup position
- /science/<name>/moving (std_msgs/Bool) -- True while a move is running

How it connects to the system:
- Commands come from the operator (web UI or `ros2 topic pub`)
- A new move is refused while one is running (send stop first)
- Position resets to 0 every time the node starts (no homing switch)
"""

# ---------------------------------
# Imports
# ---------------------------------

# ROS
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Int32

# Hardware
from science_urc.hardware.stepper_motor import StepperMotor


# ---------------------------------
# Constants
# ---------------------------------

STATUS_PERIOD_S = 0.2  # Position and moving published at 5 Hz


# ---------------------------------
# StepperNode
# ---------------------------------

class StepperNode(Node):
    """Bridge between ROS topics and one StepperMotor"""

    def __init__(self, stepper=None):
        """
        Read parameters, set up the motor, and create the topics

        Args:
            stepper: Existing StepperMotor (tests pass a fake one)

        Raises:
            ValueError: If a speed parameter isn't positive
        """
        super().__init__("science_stepper_node")

        # Parameters (snake_case: ROS names, set from the command line)
        self.declare_parameter("stepper_name", "stepper")
        self.declare_parameter("step_pin", 20)
        self.declare_parameter("dir_pin", 21)
        self.declare_parameter("enable_pin", 16)  # -1 = EN not wired (driver always on)
        self.declare_parameter("steps_per_revolution", 200)  # 200 full step, x microstep factor
        self.declare_parameter("steps_per_second", 200.0)  # 200 = one turn per second in full step
        self.declare_parameter("max_steps_per_second", 1000.0)
        self.declare_parameter("disable_when_idle", True)  # Coils off when idle (no hold torque)

        stepperName = self.get_parameter("stepper_name").value
        self.stepsPerRevolution = self.get_parameter("steps_per_revolution").value
        self.stepsPerSecond = self.get_parameter("steps_per_second").value
        maxStepsPerSecond = self.get_parameter("max_steps_per_second").value

        if (self.stepsPerSecond <= 0 or maxStepsPerSecond <= 0):
            raise ValueError("steps_per_second and max_steps_per_second must be above 0")

        # Capping the configured speed instead of refusing to start
        if (self.stepsPerSecond > maxStepsPerSecond):
            self.get_logger().warning(
                f"steps_per_second {self.stepsPerSecond} over the cap, using {maxStepsPerSecond}")
            self.stepsPerSecond = maxStepsPerSecond

        if (stepper is None):
            enablePin = self.get_parameter("enable_pin").value
            if (enablePin < 0):
                enablePin = None
            stepper = StepperMotor(
                stepPin=self.get_parameter("step_pin").value,
                dirPin=self.get_parameter("dir_pin").value,
                enablePin=enablePin,
                stepsPerRevolution=self.stepsPerRevolution,
                disableWhenIdle=self.get_parameter("disable_when_idle").value
            )
        self.stepper = stepper

        topicPrefix = f"/science/{stepperName}"
        self.create_subscription(Int32, f"{topicPrefix}/move_steps", self.onMoveSteps, 10)
        self.create_subscription(Float32, f"{topicPrefix}/move_degrees", self.onMoveDegrees, 10)
        self.create_subscription(Empty, f"{topicPrefix}/stop", self.onStop, 10)

        self.positionPublisher = self.create_publisher(Int32, f"{topicPrefix}/position_steps", 10)
        self.movingPublisher = self.create_publisher(Bool, f"{topicPrefix}/moving", 10)
        self.create_timer(STATUS_PERIOD_S, self.publishStatus)

        self.get_logger().info(
            f"Stepper '{stepperName}' ready on {topicPrefix} ({self.stepsPerSecond} steps/s)")

    def onMoveSteps(self, message):
        """
        Start a relative move in steps

        Args:
            message: std_msgs/Int32 with the step count (sign = direction)
        """
        self.startMove(message.data)

    def onMoveDegrees(self, message):
        """
        Start a relative move in degrees of the output shaft

        Args:
            message: std_msgs/Float32 with the angle (sign = direction)
        """
        # Converting to the nearest whole step
        steps = round(message.data / 360.0 * self.stepsPerRevolution)
        self.startMove(steps)

    def startMove(self, steps):
        """
        Hand a move to the motor, logging instead of crashing if it's refused

        Args:
            steps: Relative steps (sign = direction)
        """
        try:
            self.stepper.startMove(steps, self.stepsPerSecond)
        except ValueError as error:
            self.get_logger().warning(f"Move refused: {error}")
            return
        self.get_logger().info(f"Moving {steps} steps")

    def onStop(self, message):
        """
        Stop the current move

        Args:
            message: std_msgs/Empty (no data)
        """
        self.stepper.stop()
        self.get_logger().info(f"Stopped at {self.stepper.getPositionSteps()} steps")

    def publishStatus(self):
        """Publish the position and whether a move is running"""
        self.positionPublisher.publish(Int32(data=self.stepper.getPositionSteps()))
        self.movingPublisher.publish(Bool(data=self.stepper.isMoving()))

    def shutdown(self):
        """Stop the motor and turn its coils off"""
        self.stepper.close()


# ---------------------------------
# main
# ---------------------------------

def main(args=None):
    """Start the stepper node and keep it running until Ctrl+C"""
    rclpy.init(args=args)
    node = StepperNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if (__name__ == "__main__"):
    main()