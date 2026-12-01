import cv2
from cv_bridge import CvBridge
import message_filters
from msgs.msg import ImageCoord
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def frigginDepthElim(red_mask, depthImg):
  cutoff = 1500  # dist cuttoff in mm (will adjust later, once we get it detecting a single cup, because multiple cup routine will have increased necessary depth as routine goes on)
  depth_mask = np.where((depthImg > 0) & (depthImg < cutoff), 1, 0).astype(np.uint8)  # binary mask of pixels where depth is below cutoff
  single_cup = cv2.bitwise_and(red_mask, red_mask, mask=depth_mask)  # bitwised & op to single out one cup
  return single_cup


def gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup):
  contours, _ = cv2.findContours(single_cup, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)  # blob contours
  if (contours):  # checks if contours are returned, if not we should add a repositioning routine and try again
    largest_contour = max(contours, key=cv2.contourArea)  # largest cup of all the cups, aka cupboy
    M = cv2.moments(largest_contour)
    if M['m00'] != 0:
      cx = int(M['m10'] / M['m00'])  # centroid of x
      cy = int(M['m01'] / M['m00'])  # centroid of y
      return (cx, cy), largest_contour
  return None, None


class cv4cups(Node):

  def __init__(self):
    super().__init__('cv4cups')
    self.get_logger().info('cup time bih')
    self.bridge = CvBridge()
    self.fx = None
    self.fy = None
    self.cx = None
    self.cy = None
    self.camera_info_sub = self.create_subscription(CameraInfo, '/depth_cam/color/camera_info', self.camera_info_callback, 10)

    # Synchronize color and aligned depth topics so listener_callback gets both at once
    self.color_sub = message_filters.Subscriber(self, Image, '/depth_cam/color/image_raw')
    self.depth_sub = message_filters.Subscriber(self, Image, '/depth_cam/aligned_depth_to_color/image_raw')
    self.ts = message_filters.ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=0.1)
    self.ts.registerCallback(self.listener_callback)
    self.coord_pub = self.create_publisher(ImageCoord, '/imgCoord', 10)

  def camera_info_callback(self, msg):
    self.fx = msg.k[0]
    self.fy = msg.k[4]
    self.cx = msg.k[2]
    self.cy = msg.k[5]

  def get_median_depth_m(self, depthImg, contour):
    mask = np.zeros(depthImg.shape, dtype=np.uint8)
    cv2.drawContours(mask, [contour], -1, 255, -1)
    kernel = np.ones((5, 5), dtype=np.uint8)
    mask = cv2.erode(mask, kernel, iterations=1)
    valid_depths = depthImg[(mask > 0) & (depthImg > 0)]
    if len(valid_depths) == 0:
      return None
    return (float(np.median(valid_depths)) * 0.001)  # median depth in meters (for nav2 purposes)

  def pixel_to_3d(self, u, v, z_m):  # from camera frame to base link frame
    if None in (self.fx, self.fy, self.cx, self.cy):
      return None
    x = (u - self.cx) * z_m / self.fx
    y = (v - self.cy) * z_m / self.fy
    return x, y, z_m

  def listener_callback(self, color_msg, depth_msg):
    colorImg = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')  # 3 channels for blue, green, and red. Idk the camera size so we gotta generalize
    depthImg = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')  # depth img in mm (16bit i think)
    hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV)  # hsv is apparently gods gift to cv so we are using this
    kernel = np.ones((15, 15), np.uint8)  # size determines sensitivity to glare. adjust when testing on real cups
    red = cv2.inRange(hsv, (0, 150, 50), (10, 255, 255))  # grabs the first range of red with saturation in mind and nearly all brightness levels
    red2 = cv2.inRange(hsv, (160, 150, 50), (180, 255, 255))  # grabs second range of red with same constraints
    red_mask = cv2.bitwise_or(red, red2)  # red and red, in COMBINATION
    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
    single_cup = frigginDepthElim(red_mask, depthImg)  # mask with a predetermined depth cuttoff to single out a cup hopefully, and I'll add dynamic depth cuttoff
    single_cup = (single_cup > 0).astype(np.uint8) * 255  # cv2 hates binary maps for future functions so here we are
    point, largest_contour = (gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup))  # finds the rough center of the single cup
    if point is None:
      return
    debugImg = (single_cup.copy())  # this was just so i could save the image during testing
    debugImg = cv2.cvtColor(single_cup, cv2.COLOR_GRAY2BGR)
    debugImg = cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
    depth_point = self.get_median_depth_m(depthImg, largest_contour)
    if depth_point is None:
      return
    full_point = self.pixel_to_3d(point[0], point[1], depth_point)  # full point in 3d camera space
    if full_point is None:
      return
    coord_msg = ImageCoord()
    coord_msg.x = float(full_point[0])
    coord_msg.y = float(full_point[1])
    coord_msg.z = float(full_point[2])
    self.coord_pub.publish(coord_msg)  # coord of cup according to base link


def main(args=None):
  rclpy.init(args=args)
  node = cv4cups()

  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()