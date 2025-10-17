#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class TimestampPrinterNode(Node):
    def __init__(self):
        # Initialize the node with the name "timestamp_printer_node"
        super().__init__('timestamp_printer_node')
        self.get_logger().info("Node started. Subscribing to the 'joint_states' topic...")

        # Subscribe to the 'joint_states' topic
        self.subscription = self.create_subscription(
            JointState,
            'joint_states',
            self.joint_states_callback,
            10  # QoS depth
        )

        # Variable to store the previous timestamp for calculating intervals
        self.previous_timestamp = None

    def joint_states_callback(self, msg: JointState):
        """
        Callback that processes messages from the 'joint_states' topic.
        It extracts the timestamp from the message header and computes the interval
        between consecutive messages in milliseconds.
        """
        # Extract the current timestamp from the message (in seconds as a float)
        current_timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.previous_timestamp is not None:
            # Calculate the difference between timestamps in milliseconds
            time_difference_ms = (current_timestamp - self.previous_timestamp) * 1000
            #self.get_logger().info(f"Timestamp interval: {time_difference_ms:.3f} ms")

        # Update the previous timestamp with the current one
        self.previous_timestamp = current_timestamp

def main(args=None):
    # Initialize the ROS 2 Python client library
    rclpy.init(args=args)
    node = TimestampPrinterNode()

    try:
        # Keep the node running to listen for incoming messages
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Log a message when the node is stopped by the user via Ctrl+C
        node.get_logger().info("Node stopped by user.")
    finally:
        # Clean up and shut down the node
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

