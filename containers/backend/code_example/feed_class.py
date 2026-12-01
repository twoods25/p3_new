import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
from code_example.credentials import CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD, FRAME_WIDTH, FRAME_HEIGHT

class FeedPublisher(Node):
    def __init__(self, ip=CAMERA_IP, user=CAMERA_USER, password=CAMERA_PASSWORD, resolution=f"{FRAME_WIDTH}x{FRAME_HEIGHT}"):
        super().__init__('feed_publisher')
        # Give each publisher a unique variable name
        self.img_pub = self.create_publisher(Int32, '/feed', 1)
        # set to 0 from 1.0, because I want the fastest speed of the feed
        #self.timer = self.create_timer(0.033, self.feed) #0.033 may be the lowest timer
        #url to get feed
        self.url = (f"rtsp://{user}:{password}@{ip}/axis-media/media.amp"
                    f"?videocodec=h264&resolution={resolution}")
        #Frame data:
        self.frame = None
        #Timestamp for frame
        self.stamp = 0.0
        #Amount of frames
        self.frames = 0
        #Is there a error put a variable inside and print to terminal (Usually as string)
        self.error = None
        self.count = 0

    def feed(self):
        # 1. Create and populate each message
        feed_msg = Int32(data=self.count)
        #age_msg = Int32(data=25)
        #name_msg = String(data='drone_cam_01')
        #frame_msg = Int32(data=self.count * 30)
        #size_msg = Int32(data=1080)

        self.img_pub.publish(feed_msg)
        # 2. Publish each message to its respective topic
        # self.publish(counter_msg, age_msg,name_msg,frame_msg,size_msg)

        self.get_logger().info(f'Published batch #{self.count}')
        self.count += 1

    def publish(self, counter_msg, age_msg, name_msg, frame_msg, size_msg):
        self.counter_pub.publish(counter_msg)
        self.age_pub.publish(age_msg)
        self.name_pub.publish(name_msg)
        self.frame_pub.publish(frame_msg)
        self.size_pub.publish(size_msg)
        return

def main(args=None):
    rclpy.init(args=args)
    node = FeedPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
