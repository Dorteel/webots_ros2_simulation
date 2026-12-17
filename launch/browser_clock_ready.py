"""Print the browser simulator's readiness marker once the Webots clock advances.

Used by webots_example.launch.py: example worlds come from installed packages, so
the marker cannot come from a controller added to the world. A running /clock
means the world has loaded and is being simulated.
"""
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    rclpy.init()
    node = rclpy.create_node('browser_clock_ready')
    started = []
    node.create_subscription(Clock, '/clock', lambda msg: started.append(msg.clock.sec or msg.clock.nanosec),
                             qos_profile_sensor_data)
    try:
        while rclpy.ok() and not any(started):
            rclpy.spin_once(node, timeout_sec=0.5)
        print('__WEBOTS_BROWSER_READY__', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
