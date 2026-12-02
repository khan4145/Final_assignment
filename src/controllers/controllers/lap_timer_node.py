import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class LapTimer(Node):
    def __init__(self):
        super().__init__('lap_timer')

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.collision_sub = self.create_subscription(
            Bool,
            '/ego_collision',
            self.collision_callback,
            10
        )

        self.start_position = None
        self.last_position = None
        self.last_crossing = None
        self.path_distance = 0.0

        self.lap_count = 0
        self.fastest_lap = None

        self.armed = True
        self.collision_active = False
        self.success_reported = False

        self.finish_radius = 2.5
        self.minimum_lap_distance = 30.0
        self.max_lap_time = 40.0

        self.get_logger().info(
            'Lap timer started. Waiting for odometry and collision status.'
        )

    def reset_tracking(self):
        self.start_position = None
        self.last_position = None
        self.last_crossing = None
        self.path_distance = 0.0
        self.armed = True

    def collision_callback(self, msg):
        if msg.data and not self.collision_active:
            self.collision_active = True

            self.lap_count = 0
            self.fastest_lap = None
            self.success_reported = False
            self.reset_tracking()

            self.get_logger().error(
                'COLLISION DETECTED! Attempt invalid. '
                'Clean lap count reset to 0.'
            )

        elif not msg.data and self.collision_active:
            self.collision_active = False
            self.reset_tracking()

            self.get_logger().info(
                'Collision status cleared. Ready for a new attempt.'
            )

    def odom_callback(self, msg):
        if self.collision_active or self.success_reported:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        now = time.monotonic()

        if self.start_position is None:
            self.start_position = (x, y)
            self.last_position = (x, y)
            self.last_crossing = now

            self.get_logger().info(
                f'Start point recorded: x={x:.2f}, y={y:.2f}'
            )
            return

        dx = x - self.last_position[0]
        dy = y - self.last_position[1]

        self.path_distance += math.hypot(dx, dy)
        self.last_position = (x, y)

        distance_to_start = math.hypot(
            x - self.start_position[0],
            y - self.start_position[1]
        )

        if not self.armed and distance_to_start > 5.0:
            self.armed = True

        if (
            self.armed
            and self.path_distance >= self.minimum_lap_distance
            and distance_to_start <= self.finish_radius
        ):
            lap_time = now - self.last_crossing

            if lap_time >= self.max_lap_time:
                self.lap_count = 0
                self.fastest_lap = None
                self.success_reported = False
                self.get_logger().warning(
                    f'LAP TOO SLOW: {lap_time:.2f}s (limit: '
                    f'{self.max_lap_time:.2f}s). Consecutive lap count reset.'
                )
            else:
                self.lap_count += 1

                if self.fastest_lap is None or lap_time < self.fastest_lap:
                    self.fastest_lap = lap_time

                self.get_logger().info(
                    f'CLEAN LAP {self.lap_count}/10 | '
                    f'Time: {lap_time:.2f} seconds | '
                    f'Fastest: {self.fastest_lap:.2f} seconds'
                )

            self.last_crossing = now
            self.path_distance = 0.0
            self.armed = False

            if self.lap_count >= 10:
                self.success_reported = True
                self.get_logger().info(
                    'SUCCESS: 10 consecutive laps completed '
                    'without a detected collision! '
                    f'Fastest lap: {self.fastest_lap:.2f} seconds.'
                )


def main(args=None):
    rclpy.init(args=args)
    node = LapTimer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
