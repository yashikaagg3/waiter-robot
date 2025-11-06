import rclpy
from rclpy.node import Node

import serial
import threading
import PathJoinSubstitution

from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu

class ArduinoBridgeNode(Node):
    def __init__(self):
        super().__init__('arduino_bridge')

        # Serial connection
        self.ser = serial.Serial("/dev/ttyUSB0", 9600, timeout=0.01)

        # Publishers
        self.imu_publisher = self.create_publisher(Imu, 'imu/data', 10)
        self.encoder_publisher = self.create_publisher(Int32MultiArray, 'encoder/data', 10)

        # Subscriber
        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Start thread to read from Arduino
        self.read_thread = threading.Thread(target=self.read_from_arduino)
        self.read_thread.start()

    # Message Format: {"lx": linear_x, "az": angular_z}
    def cmd_vel_callback(self, msg):
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        data = {
            "lx": linear_x,
            "az": angular_z
        }
        line = json.dumps(data) + '\n'
        self.ser.write(line.encode('utf-8'))

    
    def read_from_arduino(self):
        while rclpy.ok():
            line = self.ser.readline().decode('utf-8').strip()
            if line:
                data = json.loads(line)
                
                if "enc" in data:
                    # TODO: Publish encoder data
                
                if "imu" in data:
                    # TODO: Publish IMU data
                    
    def destroy_node(self):
        self.read_thread.join()
        self.ser.close()
        super().destroy_node()
        
def main(args=None):
    rclpy.init(args=args)
    arduino_bridge_node = ArduinoBridgeNode()
    rclpy.spin(arduino_bridge_node)
    arduino_bridge_node.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()