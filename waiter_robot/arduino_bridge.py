import rclpy
from rclpy.node import Node

import serial
import threading
import time
import math

from geometry_msgs.msg import Twist, Quaternion
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler


class ArduinoBridgeNode(Node):
    def __init__(self):
        super().__init__('arduino_bridge')

        # Serial connection
        self.ser = serial.Serial("/dev/ttyUSB0", 9600, timeout=0.01)

        # Publishers
        self.imu_publisher = self.create_publisher(Imu, 'imu/data', 10)
        self.odom_publisher = self.create_publisher(Odometry, 'wheel/odom', 10)

        # Subscriber
        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        self.prev_left = None
        self.prev_right = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = time.time()
        
        self.declare_parameter('wheel_radius', 0.0635)
        self.declare_parameter('track_width', 0.48)
        self.declare_parameter('ticks_per_rev', 1300.0)
        
        self.R = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.B = self.get_parameter('track_width').get_parameter_value().double_value
        self.T = self.get_parameter('ticks_per_rev').get_parameter_value().double_value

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
                    self.get_odom_data(data["enc"][0], data["enc"][1])
                    
                    odom = Odometry()
                    odom.header.stamp = self.get_clock().now().to_msg()
                    odom.header.frame_id = 'odom'
                    odom.child_frame_id = 'base_link'
                    odom.pose.pose.position.x = self.x
                    odom.pose.pose.position.y = self.y
                    odom.pose.pose.position.z = 0.0
                    
                    quat = tf_transformations.quaternion_from_euler(0, 0, self.yaw)
                    odom.pose.pose.orientation = Quaternion(
                        x=quat[0],
                        y=quat[1],
                        z=quat[2],
                        w=quat[3]
                    )
                    self.odom_publisher.publish(odom)
                
                if "imu" in data:
                    imu_msg = Imu()
                    imu_msg.header.stamp = self.get_clock().now().to_msg()
                    imu_msg.header.frame_id = 'base_link'
                    imu_msg.linear_acceleration.x = data["imu"][0]
                    imu_msg.linear_acceleration.y = data["imu"][1]
                    imu_msg.linear_acceleration.z = data["imu"][2]
                    imu_msg.angular_velocity.x = data["imu"][3]
                    imu_msg.angular_velocity.y = data["imu"][4]
                    imu_msg.angular_velocity.z = data["imu"][5]
                    
                    self.imu_publisher.publish(imu_msg)
                    
                    
    def get_odom_data(self, left, right):
        
        if self.prev_left is not None:
            now_time = time.time()
            dt = now_time - self.last_time
            self.last_time = now_time
            
            delta_left = left - self.prev_left
            delta_right = right - self.prev_right
            
            left_dist = 2 * math.pi * self.R * ( delta_left / self.T)
            right_dist = 2 * math.pi * self.R * ( delta_right / self.T)
            
            d_center = (left_dist + right_dist) / 2.0
            d_theta = (right_dist - left_dist) / self.B
            
            self.x += d_center * math.cos(self.yaw)
            self.y += d_center * math.sin(self.yaw)
            self.yaw += d_theta
            
            self.prev_left = left
            self.prev_right = right
        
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