"""Local Python API: subscribe alongside ROS consumers without reopening USB."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, PointCloud2, CameraInfo
from .wire import image_array, cloud_array

class D457Client(Node):
    def __init__(self,namespace="/camera/d457"):
        super().__init__("d457_python_client")
        self.latest={};self.sequences={}
        topics={"color/image_raw":Image,"depth/image_rect_raw":Image,
            "aligned_depth_to_color/image_raw":Image,"infra1/image_rect_raw":Image,
            "infra2/image_rect_raw":Image,"depth/color/points":PointCloud2,
            "gyro/sample":Imu,"accel/sample":Imu,"imu":Imu,
            "color/camera_info":CameraInfo,"depth/camera_info":CameraInfo}
        self._subs=[self.create_subscription(cls,namespace+"/"+name,
            lambda msg,key=name:self._receive(key,msg),qos_profile_sensor_data) for name,cls in topics.items()]

    def _receive(self,key,msg):
        self.latest[key]=msg;self.sequences[key]=self.sequences.get(key,0)+1

    def poll(self,timeout=.1):
        rclpy.spin_once(self,timeout_sec=timeout)
        return dict(self.latest)

    def image(self,name="color/image_raw"):
        return image_array(self.latest[name]).copy()

    def points(self,max_points=400000):
        return cloud_array(self.latest["depth/color/points"],max_points)

def main():
    rclpy.init();camera=D457Client();last=time.monotonic()
    try:
        while rclpy.ok():
            camera.poll(.1)
            if time.monotonic()-last>1.:
                print({name:count for name,count in camera.sequences.items()},flush=True);last=time.monotonic()
    except KeyboardInterrupt: pass
    finally: camera.destroy_node();rclpy.shutdown()

if __name__=="__main__": main()
