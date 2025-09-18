import cv2
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import yaml
import time
import threading

class RTMPStreamer(Node):
    def __init__(self):
        super().__init__('rtmp_streamer')
        self.publisher_ = self.create_publisher(Image, 'video_frames', 10)
        self.bridge = CvBridge()

        config_path = os.path.join(os.path.dirname(__file__), 'params', 'config.yaml')
        if not os.path.isfile(config_path):
            self.get_logger().error(f'Config file not found: {config_path}')
            return

        with open(config_path, 'r') as file:
            config = yaml.safe_load(file)

        namespace = config['ros__parameters']['namespace']
        server_ip = config['ros__parameters']['server_ip']
        rtmp_port = config['ros__parameters']['rtmp_port']
        self.rtmp_url = f'rtmp://{server_ip}:{rtmp_port}/live'

        self.get_logger().info(f'Connecting to RTMP stream at {self.rtmp_url}')
        self.cap = None
        self.stream_thread = threading.Thread(target=self.open_stream, daemon=True)
        self.stream_thread.start()

        self.timer = self.create_timer(0.01, self.timer_callback) 

    def open_stream(self):
        retries = 10
        for i in range(retries):
            cap = cv2.VideoCapture(self.rtmp_url)
            if cap.isOpened():
                self.get_logger().info('Successfully opened RTMP stream.')
                self.cap = cap
                return
            else:
                self.get_logger().warn(f'Failed to open RTMP stream. Retrying {i+1}/{retries}...')
                time.sleep(2)
        self.get_logger().error('Failed to open RTMP stream after several retries.')

    def timer_callback(self):
        if not self.cap or not self.cap.isOpened():
            self.get_logger().warn('RTMP stream is not opened.')
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to read frame from RTMP stream.')
            return
        
        # Check the frame size and type
        if frame is not None:
            self.get_logger().debug(f'Frame received: {frame.shape}, dtype: {frame.dtype}')
        else:
            self.get_logger().error('Received an empty frame.')

        # Convert the frame to ROS Image message
        ros_image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        self.publisher_.publish(ros_image)

    def destroy(self):
        if self.cap:
            self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RTMPStreamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.destroy()
    rclpy.shutdown()

if __name__ == '__main__':
    main()