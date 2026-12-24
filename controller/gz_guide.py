#!/usr/bin/env python3
"""Gazebo Harmonic native transport adapter (no ROS install required)."""
import time
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.stringmsg_pb2 import StringMsg
from runtime import Runtime, arguments, image_bgr

def main():
    a=arguments(); r=Runtime(a);node=Node()
    def camera(msg):
        try:
            fmt=Image.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_number[msg.pixel_format_type].name
            enc={'RGB_INT8':'rgb8','BGR_INT8':'bgr8','RGBA_INT8':'rgba8','BGRA_INT8':'bgra8'}[fmt]
            r.image(image_bgr(msg.data,msg.width,msg.height,msg.step or msg.width*(4 if 'a' in enc else 3),enc))
        except Exception as e: print('Camera:',e,flush=True)
    def lidar(m):
        r.lidar(m.ranges,m.angle_min,m.angle_step,m.range_min,m.range_max)
    def odom(m):
        q=m.pose.orientation;r.odom(q.x,q.y,q.z,q.w)
    for cls,topic,cb in [(Image,a.camera,camera),(LaserScan,a.scan,lidar),(Odometry,a.odom,odom)]:
        if not node.subscribe(cls,topic,cb):raise RuntimeError('Cannot subscribe '+topic)
    vpub=node.advertise(a.cmd,Twist)
    dp=node.advertise(a.debug,Image)
    sp=node.advertise(a.status,StringMsg); ep=node.advertise(a.error,StringMsg)
    try:
        while True:
            c,debug,s=r.tick()
            m=Twist();m.linear.x=c.v;m.angular.z=c.w;vpub.publish(m)
            sp.publish(StringMsg(data=s))
            if c.state=='ERROR':ep.publish(StringMsg(data=c.error))
            if debug is not None:
                rgb=debug[:,:,::-1].copy()
                im=Image(width=rgb.shape[1],height=rgb.shape[0],step=rgb.shape[1]*3,data=rgb.tobytes())
                im.pixel_format_type=Image.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_name['RGB_INT8'].number
                dp.publish(im)
            time.sleep(.10)
    except KeyboardInterrupt:pass
    finally:
        r.stop.set()
        for _ in range(3):vpub.publish(Twist());time.sleep(.1)
if __name__=='__main__':main()
