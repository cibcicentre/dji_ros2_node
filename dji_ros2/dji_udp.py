import struct
import os
import yaml
import threading
import socket
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from geometry_msgs.msg import TransformStamped
import tf2_ros
import math
import transforms3d

def parse_aircraft_data(data):
    # Define the structure format: 
    # '!': Network byte order (big-endian)
    # 'B': unsigned char (1 byte) for aircraftFlyingStatus (boolean)
    # 'i': int (4 bytes) for the integers
    # 'd': double (8 bytes) for the doubles
    format_str = '!Biiiiiidddddddddddd'

    # Calculate the expected size based on the format string
    expected_size = struct.calcsize(format_str)
    
    # Validate the size of the incoming data
    if len(data) != expected_size:
        raise ValueError(f"Expected {expected_size} bytes, but got {len(data)} bytes")
    
    # Print the raw data for debugging
    #print("Raw Data:", data)
    
    # Unpack the data according to the structure
    unpacked_data = struct.unpack(format_str, data)
    
    # Print the unpacked data for debugging
    #print("Unpacked Data:", unpacked_data)
    
    # Map the unpacked data to a dictionary
    aircraft_data = {
        'aircraftFlyingStatus': bool(unpacked_data[0]),
        'aircraftFlightTime': unpacked_data[1],
        'aircraftUltrasonicHeight': unpacked_data[2],
        'aircraftWindSpeed': unpacked_data[3],
        'batteryPercentage': unpacked_data[4],
        'batteryVoltage': unpacked_data[5],
        'batteryCurrent': unpacked_data[6],
        'gimbalRoll': unpacked_data[7],
        'gimbalPitch': unpacked_data[8],
        'gimbalYaw': unpacked_data[9],
        'aircraftRoll': unpacked_data[10],
        'aircraftPitch': unpacked_data[11],
        'aircraftYaw': unpacked_data[12],
        'aircraftLongitude': unpacked_data[13],
        'aircraftLatitude': unpacked_data[14],
        'aircraftAltitude': unpacked_data[15],
        'aircraftVelocityX': unpacked_data[16],
        'aircraftVelocityY': unpacked_data[17],
        'aircraftVelocityZ': unpacked_data[18]
    }
    
    return aircraft_data

class ROS2Node(Node):
    server_socket = None
    aircraft_ip = None
    twist_port = None

    def __init__(self, namespace):
        super().__init__('dji_udp_node', namespace=namespace)
        self.gps_publisher = self.create_publisher(NavSatFix, 'gps_topic', 10)
        self.gimbal_pitch_publisher = self.create_publisher(Float64, 'gimbal_pitch_topic', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Create a subscriber for the cmd_vel topic
        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            f'{namespace}/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        self.data_lock = threading.Lock()
        self.data_ready = threading.Event()
        self.raw_data_buffer = bytearray()
        self.parsed_data_buffer = None
        self.expected_size = struct.calcsize('!Biiiiiidddddddddddd')
        self.timer = self.create_timer(0.1, self.publish_ros_data)  # 10 Hz

    def start_udp_server(self, ip, port, aircraft_ip, twist_port):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.server_socket.bind((ip, port))
        self.get_logger().info(f'UDP server started on {ip}:{port}')
        self.aircraft_ip = aircraft_ip
        self.twist_port = twist_port

        try:
            while True:
                try:
                    data, client_address = self.server_socket.recvfrom(1024)  # Buffer size is 1024 bytes
                    #self.get_logger().info(f'Received data from {client_address} with size {len(data)} bytes')
                    if not data:
                        self.get_logger().info('No data received. Client may have closed connection.')
                        break

                    self.raw_data_buffer.extend(data)

                    if len(self.raw_data_buffer) >= self.expected_size:
                        complete_data = self.raw_data_buffer[:self.expected_size]
                        self.raw_data_buffer = self.raw_data_buffer[self.expected_size:]
                        try:
                            aircraft_data = parse_aircraft_data(complete_data)
                            #print("Converted Data:", aircraft_data)  # Print the converted data
                            with self.data_lock:
                                self.parsed_data_buffer = aircraft_data
                                self.data_ready.set()
                        except ValueError as e:
                            self.get_logger().error(f'Error occurred: {e}')

                except socket.timeout:
                    self.get_logger().info('Connection timed out. Closing connection.')
                    break
                except Exception as e:
                    self.get_logger().error(f'Error occurred: {e}')
                    break
        finally:
            self.server_socket.close()
            self.get_logger().info('UDP server closed.')

    def publish_ros_data(self):
        if not self.data_ready.is_set():
            return
        
        with self.data_lock:
            data = self.parsed_data_buffer
            self.data_ready.clear()

        try:
            # Publish GPS data
            gps_msg = NavSatFix()
            gps_msg.altitude = data["aircraftAltitude"]
            gps_msg.latitude = data["aircraftLatitude"]
            gps_msg.longitude = data["aircraftLongitude"]
            self.gps_publisher.publish(gps_msg)

            # Publish Gimbal Pitch data
            gimbal_pitch_msg = Float64()
            gimbal_pitch_msg.data = data["gimbalPitch"]
            self.gimbal_pitch_publisher.publish(gimbal_pitch_msg)

            # Broadcast transform
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'aircraft'
            transform.transform.translation.x = data["aircraftVelocityY"]
            transform.transform.translation.y = data["aircraftVelocityX"]
            transform.transform.translation.z = -data["aircraftVelocityZ"]

            # Convert degrees to radians
            roll_rad = math.radians(data["aircraftRoll"])
            pitch_rad = -math.radians(data["aircraftPitch"])
            yaw_rad = -math.radians(data["aircraftYaw"])
            # Convert to quaternion
            quaternion = transforms3d.euler.euler2quat(roll_rad, pitch_rad, yaw_rad)
            transform.transform.rotation.x = quaternion[1]
            transform.transform.rotation.y = quaternion[2]
            transform.transform.rotation.z = quaternion[3]
            transform.transform.rotation.w = quaternion[0]

            self.tf_broadcaster.sendTransform(transform)

        except KeyError as e:
            self.get_logger().error(f"Missing key in message: {e}")
        except ValueError as e:
            self.get_logger().error(f"Invalid value in message: {e}")
  
    def cmd_vel_callback(self, msg):
        # Extract the 6 values from the Twist message
        linear_x = msg.linear.x
        linear_y = msg.linear.y
        linear_z = msg.linear.z
        angular_x = msg.angular.x
        angular_y = msg.angular.y
        angular_z = msg.angular.z
        
        # Pack the data into a byte array in network byte order (big-endian)
        data = struct.pack('!6f', linear_x, linear_y, linear_z, angular_x, angular_y, angular_z)

        try:
            # Send the data to the client via UDP
            self.server_socket.sendto(data, (self.aircraft_ip, self.twist_port))
            self.get_logger().info(f'Sent cmd_vel data to UDP client: {data}')
        except socket.error as e:
            self.get_logger().error(f'Failed to send data: {e}')


def main(args=None):
    rclpy.init(args=args)

    # Load parameters from the YAML file
    config_path = os.path.join(os.path.dirname(__file__), 'params', 'config.yaml')
    with open(config_path, 'r') as file:
        config = yaml.safe_load(file)

    server_ip = config['ros__parameters']['server_ip']
    port = config['ros__parameters']['port']
    namespace = config['ros__parameters']['namespace']
    aircraft_ip = config['ros__parameters']['aircraft_ip']
    twist_port = config['ros__parameters']['twist_port']

    ros2_node = ROS2Node(namespace)

    udp_thread = threading.Thread(target=ros2_node.start_udp_server, args=(server_ip, port, aircraft_ip, twist_port))
    udp_thread.start()

    try:
        rclpy.spin(ros2_node)
    except KeyboardInterrupt:
        ros2_node.get_logger().info('Shutting down ROS2 Node.')
    finally:
        ros2_node.destroy_node()
        rclpy.shutdown()
        udp_thread.join()

if __name__ == '__main__':
    main()