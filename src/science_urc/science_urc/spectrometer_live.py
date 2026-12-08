"""
Live text view of the spectrometer for bench testing over SSH (no monitor needed).

Runs on: the Science Raspberry Pi, inside the running urc_science container.
Launched by: hand, while spectrometer_node is running:
    docker exec -it urc_science bash -c \
        'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash &&
         ros2 run science_urc spectrometer_live'

Subscribes to:
  /science/spectrometer/intensity (std_msgs/Float32MultiArray) - raw intensity per pixel column

Prints one bar per 50-pixel section, redrawn up to 5 times a second, plus the brightest pixel.
A real spectrum shows as a hump or peaks in some sections; an even rise across every section
usually means the rows being read are not on the spectrum band. Stop it with Ctrl+C.

How it connects to the system:
  - spectrometer_node publishes the intensity; this tool only reads it
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

# Pixels averaged into each bar (800 px wide frames give 16 bars)
SECTION_PX = 50

# Bar length, in characters, for the brightest possible value (255)
BAR_CHARS = 50

# Shortest time between redraws, in seconds (5 per second keeps SSH output readable)
REDRAW_S = 0.2

# Terminal codes that move the cursor home and clear the screen before each redraw
CLEAR_SCREEN = '\033[H\033[J'


class SpectrometerLive(Node):
    """Redraw a text bar chart of the latest spectrum."""

    def __init__(self):
        """Subscribe to the spectrometer intensity topic."""
        super().__init__('spectrometer_live')
        self.last_draw = 0.0

        # System: published by spectrometer_node at its sample_rate (10 Hz by default)
        self.create_subscription(Float32MultiArray, '/science/spectrometer/intensity',
                                 self.show, 1)

    def show(self, message):
        """
        Print the bar chart for one spectrum, at most every REDRAW_S seconds.

        Args:
            message: std_msgs/Float32MultiArray with one intensity (0-255) per pixel column.
        """
        now = time.monotonic()
        if now - self.last_draw < REDRAW_S or not message.data:
            return
        self.last_draw = now

        values = list(message.data)
        peak = max(values)
        lines = [f'{CLEAR_SCREEN}max {peak:.0f} at pixel {values.index(peak)} of {len(values)}'
                 '   (Ctrl+C to stop)']
        for start in range(0, len(values), SECTION_PX):
            section = values[start:start + SECTION_PX]
            average = sum(section) / len(section)
            bar = '#' * int(average / 255 * BAR_CHARS)
            lines.append(f'{start:4d}-{start + len(section) - 1:<4d} {average:6.1f} {bar}')
        print('\n'.join(lines), flush=True)


def main():
    """Start the viewer and keep it running until Ctrl+C."""
    rclpy.init()
    node = SpectrometerLive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
