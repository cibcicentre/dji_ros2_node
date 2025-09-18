import socket
import threading
import os
import yaml
import struct
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
import numpy as np
from dji_ros2_utility.srv import Trigger
from dji_ros2_utility.srv import SetFloat
from threading import Lock

# Define the TCP message structure
tcp_message = {
    "message_type": 1,
    "message_length": 1,
    "message_data": 1
}

class TCPServer(Node):
    hasTakeOff = False
    hasLanding = False
    basic_service_request = ''
    client_socket = None
    client_address = None
    receive_message = None
    image_message_width = 1440
    image_message_height = 1080
    image_message_size = image_message_width * image_message_height * 4 + 1 + 4  # Image + 1 bool + 1 int
    #6220800

    def __init__(self, namespace, ip, port):
        super().__init__('tcp_server', namespace=namespace)
        self.publisher_ = self.create_publisher(String, 'tcp_data', 10)
        self.bridge = CvBridge()
        self.image_publisher = self.create_publisher(Image, 'image_topic', 10)
        self.ip = ip
        self.port = port
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.bind((self.ip, self.port))
        self.server_socket.listen(5)
        self.get_logger().info(f'TCP server started on {self.ip}:{self.port}')
        self.accept_thread = threading.Thread(target=self.accept_connections, daemon=True)
        self.accept_thread.start()

        # Create the services
        self.take_off_srv = self.create_service(Trigger, 'request_basic_service', self.request_basic_service)
        self.set_float_srv = self.create_service(SetFloat, 'request_set_float_service', self.request_set_float_service)
        self.image_srv = self.create_service(Trigger, 'request_image_service', self.request_image_service)
        self.takeoff_service_response = ''
        self.landing_service_request = ''

        # Shared responses dictionary and lock for thread safety
        self.responses = {}
        self.lock = Lock()
        self.image_received_event = threading.Event()

    def accept_connections(self):
        while rclpy.ok():
            client_socket, client_address = self.server_socket.accept()
            self.get_logger().info(f'Accepted connection from {client_address}')
            client_thread = threading.Thread(target=self.handle_client, args=(client_socket,), daemon=True)
            client_thread.start()

    def handle_client(self, client_socket):
        self.client_socket = client_socket
        accumulated_data = bytearray()
        try:
            while rclpy.ok():
                receive_message = client_socket.recv(4096)  # Receive data in chunks
                if not receive_message:
                    break

                accumulated_data.extend(receive_message)

                # Check if the accumulated data contains a control message or binary data
                try:
                    message = accumulated_data.decode('utf-8')
                    if len(message) <= 10:
                        self.get_logger().info(f'Received: {message}')
                        self.publish_message(message)
                        with self.lock:
                            self.responses[message] = message
                        accumulated_data.clear()  # Clear the buffer after processing the control message
                    else:
                        raise UnicodeDecodeError('utf-8', accumulated_data, 0, len(accumulated_data), 'Not a control message')
                except UnicodeDecodeError:
                    # Handle image data
                    if len(accumulated_data) >= self.image_message_size:
                        # Take the whole buffer except the last byte
                        image_data = accumulated_data[:6220800]

                        # Construct the sensor image message
                        try:
                            image_np = np.frombuffer(image_data, dtype=np.uint8).reshape((1080, 1440, 4))
                            ros_image = self.bridge.cv2_to_imgmsg(image_np, encoding="rgba8")

                            # Publish the image message
                            self.image_publisher.publish(ros_image)

                            with self.lock:
                                self.responses['image'] = 'Image received and published'
                            self.image_received_event.set()  # Signal that the image has been processed
                        except ValueError as e:
                            self.get_logger().error(f'Error processing image data: {e}')
                            with self.lock:
                                self.responses['image'] = 'Failed to process image data'
                        accumulated_data.clear()  # Clear the buffer after processing the image data
                    else:
                        with self.lock:
                            self.responses['image'] = 'Failed to receive the complete image'
        finally:
            client_socket.close()

    def publish_message(self, message):
        msg = String()
        msg.data = message
        self.publisher_.publish(msg)

    def request_image_service(self, request, response):
        tcp_message = ""

        if request.name == 'get_image':
            tcp_message = "3,1,1"
            self.get_logger().info('Image request received')

            # Send the request message
            self.send_tcp_message(tcp_message)

            # Wait for the image to be received and published
            if self.image_received_event.wait(timeout=10):  # Adjust the timeout as needed
                response.success = True
                response.message = 'Image received and published'
            else:
                response.success = False
                response.message = 'Failed to receive image in time'
            self.image_received_event.clear()  # Reset the event for future use
        return response

    def request_set_float_service(self, request, response):
        tcp_message = ""

        if request.name == 'set_gimbal_pitch':
            tcp_message = "2,1," + str(request.value)  # message_type, message_length, message_data
            self.get_logger().info('Set Gimbal Pitch request received')

        self.send_tcp_message(tcp_message)

        with self.lock:
            tcp_response = self.responses.get(tcp_message, 'false')

        response.success = tcp_response == 'true'
        response.message = 'Client response: ' + str(response.success)
        return response

    def request_basic_service(self, request, response):
        self.basic_service_request = request.name  # Use the correct attribute name
        tcp_message = ""

        if request.name == 'take_off':
            tcp_message = "1,1,1"  # message_type, message_length, message_data
            self.get_logger().info('Take off request received')
        elif request.name == 'landing':
            tcp_message = "1,1,2"
            self.get_logger().info('Landing request received')
        elif request.name == 'enable_virtual_stick':
            tcp_message = "1,1,3"
            self.get_logger().info('Enable Virtual Stick request received')
        elif request.name == 'disable_virtual_stick':
            tcp_message = "1,1,4"
            self.get_logger().info('Disable Virtual Stick request received')
        elif request.name == 'enable_advanced_mode':
            tcp_message = "1,1,5"
            self.get_logger().info('Enable Virtual Stick Advanced Mode request received')
        elif request.name == 'disable_advanced_mode':
            tcp_message = "1,1,6"
            self.get_logger().info('Disable Virtual Stick Advanced Mode request received')
        elif request.name == 'take_picture':
            tcp_message = "1,1,7"
            self.get_logger().info('Take Picture request received')
        else:
            self.get_logger().info('Invalid request received')
            response.success = False
            response.message = 'Invalid request received'
            return response

        self.send_tcp_message(tcp_message)

        with self.lock:
            tcp_response = self.responses.get(tcp_message, 'false')

        response.success = tcp_response == 'true'
        response.message = 'Client response: ' + str(response.success)
        return response

    def send_tcp_message(self, message):
        if self.client_socket:
            try:
                message_bytes = message.encode()
                message_size = struct.pack('!I', len(message_bytes))  # Pack message size as 4 bytes
                self.client_socket.sendall(message_size + message_bytes)
            except Exception as e:
                self.get_logger().error(f'Error sending message: {e}')
                return False
        else:
            self.get_logger().error('No client connected')
            return False


def main(args=None):
    rclpy.init(args=args)

    # Load parameters from the YAML file
    config_path = os.path.join(os.path.dirname(__file__), 'params', 'config.yaml')
    with open(config_path, 'r') as file:
        config = yaml.safe_load(file)

    namespace = config['ros__parameters']['namespace']
    server_ip = config['ros__parameters']['server_ip']
    port = config['ros__parameters']['service_port']

    node = TCPServer(namespace, server_ip, port)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()