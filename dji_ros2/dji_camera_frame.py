import socket
import threading
import os
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

class ImageReceiver(Node):
    def __init__(self, namespace):
        super().__init__('image_receiver', namespace=namespace)
        self.publisher_ = self.create_publisher(Image, 'image/raw', 10)
        self.width = 1440
        self.height = 1080
        self.frame_size = 2332880  # Specific frame size for YUV420_888 format
        self.buffer = bytearray()

    def yuv420_to_rgb(self, yuv_data):
        y_size = self.width * self.height
        uv_size = y_size // 4
        y_plane = yuv_data[:y_size]
        u_plane = yuv_data[y_size:y_size + uv_size]
        v_plane = yuv_data[y_size + uv_size:]

        rgb_data = bytearray(self.width * self.height * 3)

        for j in range(self.height):
            for i in range(self.width):
                y = y_plane[j * self.width + i] & 0xFF
                u = u_plane[(j // 2) * (self.width // 2) + (i // 2)] & 0xFF
                v = v_plane[(j // 2) * (self.width // 2) + (i // 2)] & 0xFF

                c = y - 16
                d = u - 128
                e = v - 128

                r = (298 * c + 409 * e + 128) >> 8
                g = (298 * c - 100 * d - 208 * e + 128) >> 8
                b = (298 * c + 516 * d + 128) >> 8

                r = 0 if r < 0 else (255 if r > 255 else r)
                g = 0 if g < 0 else (255 if g > 255 else g)
                b = 0 if b < 0 else (255 if b > 255 else b)

                rgb_index = (j * self.width + i) * 3
                rgb_data[rgb_index] = r
                rgb_data[rgb_index + 1] = g
                rgb_data[rgb_index + 2] = b

        return rgb_data

    def start_udp_server(self, udp_ip, udp_port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((udp_ip, udp_port))
        self.get_logger().info(f"Listening on {udp_ip}:{udp_port}")

        while rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(1400)  # Receive 1400 bytes at a time
                self.buffer.extend(data)

                # Check if we have enough data in the buffer to form a complete frame
                if len(self.buffer) >= self.frame_size:
                    frame_data = self.buffer[:self.frame_size]
                    self.buffer = self.buffer[self.frame_size:]

                    rgb_data = self.yuv420_to_rgb(frame_data)

                    msg = Image()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.height = self.height
                    msg.width = self.width
                    msg.encoding = "rgb8"
                    msg.is_bigendian = False
                    msg.step = self.width * 3
                    msg.data = list(rgb_data)  # Ensure data is in the correct format

                    self.publisher_.publish(msg)
                    self.get_logger().info("Published an image frame")
            except Exception as e:
                self.get_logger().error(f"Error receiving data: {e}")

def main(args=None):
    rclpy.init(args=args)

    # Load parameters from the YAML file
    config_path = os.path.join(os.path.dirname(__file__), 'params', 'config.yaml')
    with open(config_path, 'r') as file:
        config = yaml.safe_load(file)

    server_ip = config['ros__parameters']['server_ip']
    port = config['ros__parameters']['camera_port']
    namespace = config['ros__parameters']['namespace']

    image_receiver = ImageReceiver(namespace)

    udp_thread = threading.Thread(target=image_receiver.start_udp_server, args=(server_ip, port))
    udp_thread.start()

    try:
        rclpy.spin(image_receiver)
    except KeyboardInterrupt:
        image_receiver.get_logger().info('Shutting down ImageReceiver Node.')
    finally:
        image_receiver.sock.close()
        image_receiver.destroy_node()
        rclpy.shutdown()
        udp_thread.join()

if __name__ == '__main__':
    main()