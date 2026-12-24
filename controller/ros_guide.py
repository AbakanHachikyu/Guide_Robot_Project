#!/usr/bin/env python3
"""ROS 2 Jazzy adapter using the same controller and YOLO inference."""
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from runtime import Runtime,arguments,image_bgr
try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge=None

class Guide(Node):
    def __init__(self,a):
        super().__init__('visual_guide')
        self.r=Runtime(a);self.bridge=CvBridge() if CvBridge else None
        self.v=self.create_publisher(Twist,a.cmd,10)
        self.d=self.create_publisher(Image,a.debug,10)
        self.s=self.create_publisher(String,a.status,10)
        self.e=self.create_publisher(String,a.error,10)
        self.create_subscription(Image,a.camera,self.camera,qos_profile_sensor_data)
        self.create_subscription(LaserScan,a.scan,self.lidar,qos_profile_sensor_data)
        self.create_subscription(Odometry,a.odom,self.odom,qos_profile_sensor_data)
        self.create_timer(.1,self.tick)
    def camera(self,m):
        try:
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding='bgr8') if self.bridge else image_bgr(m.data,m.width,m.height,m.step,m.encoding)
            self.r.image(img)
        except Exception as e:self.get_logger().error(str(e))
    def lidar(self,m):
        self.r.lidar(m.ranges,m.angle_min,m.angle_increment,m.range_min,m.range_max)
    def odom(self,m):
        q=m.pose.pose.orientation;self.r.odom(q.x,q.y,q.z,q.w)
    def tick(self):
        c,debug,s=self.r.tick();m=Twist();m.linear.x=c.v;m.angular.z=c.w;self.v.publish(m)
        self.s.publish(String(data=s))
        if c.state=='ERROR':self.e.publish(String(data=c.error))
        if debug is not None:
            if self.bridge:im=self.bridge.cv2_to_imgmsg(debug,encoding='bgr8')
            else:
                im=Image();im.height,im.width=debug.shape[:2];im.encoding='bgr8'
                im.step=im.width*3;im.data=debug.tobytes()
            im.header.stamp=self.get_clock().now().to_msg();self.d.publish(im)
def main():
    a=arguments();rclpy.init();n=Guide(a)
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.r.stop.set()
        if rclpy.ok():n.v.publish(Twist())
        n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
