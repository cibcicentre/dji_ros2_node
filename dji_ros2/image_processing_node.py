import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from dji_ros2_utility.srv import Trigger

class ImageProcessingNode(Node):

    def __init__(self):
        super().__init__('image_processing_node')
        self.subscription = self.create_subscription(
            Image,
            'sensor_image_topic',
            self.image_callback,
            10)
        self.subscription  # prevent unused variable warning

        self.client = self.create_client(Trigger, 'get_image')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('GetImage service not available, waiting again...')

        self.call_service()

    def image_callback(self, msg):
        self.get_logger().info('Received image')
        # Process the image here

    def call_service(self):
        request = Trigger.Request()
        future = self.client.call_async(request)
        future.add_done_callback(self.service_callback)

    def service_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('GetImage service call succeeded')
            else:
                self.get_logger().error('GetImage service call failed')
        except Exception as e:
            self.get_logger().error(f'GetImage service call failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = ImageProcessingNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()