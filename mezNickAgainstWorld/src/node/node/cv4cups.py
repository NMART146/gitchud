import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from rosbot_msgs.msg import ImageCoord, BlockDetection
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from message_filters import Subscriber, ApproximateTimeSynchronizer


def frigginDepthElim(red_mask, depthImg, cutoff):
	depth_mask = np.where((depthImg > 0) & (depthImg < cutoff), 1, 0).astype(np.uint8) # binary mask of pixels where depth is below cutoff
	single_cup = cv2.bitwise_and(red_mask, red_mask, mask=depth_mask) # bitwised & op to single out one cup
	return single_cup


def gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup):
	contours, _ = cv2.findContours(single_cup, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
	results = []
	for contour in contours:
		M = cv2.moments(contour)
		if M["m00"] != 0:
			cx = int(M["m10"] / M["m00"])
			cy = int(M["m01"] / M["m00"])
			results.append(((cx, cy), contour))
	return results # Returns a list of ((cx, cy), contour) tuples -- a LIST, possibly empty, not a single (point, contour)


def find_cups(red_mask, depthImg, cutoff): # depth cut + contour search in one step so the retry loop stays short
	single_cup = frigginDepthElim(red_mask, depthImg, cutoff)
	single_cup = (single_cup > 0).astype(np.uint8) * 255 # cv2 hates binary maps for future functions so here we are
	return gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup), single_cup


def coord_adjust(point):
	# point comes from pixel_to_3d, so it's in the camera OPTICAL frame: x right, y down, z forward (NOT base_link)
	# push the measured front-surface point back by one cup radius along the horizontal line of sight
	x, y, z = point # pixel_to_3d returns a tuple, which can't be assigned into, so build a new one instead
	radius = 0.05 # filler value for cup radius in cm
	angle = np.arctan2(x, z) # horizontal bearing to the cup
	x_adj = x + radius*np.sin(angle)
	z_adj = z + radius*np.cos(angle)
	return x_adj, y, z_adj



class cv4cups(Node):
	def __init__(self):
		super().__init__('cv4cups')
		self.get_logger().info('cup time bih')
		self.bridge = CvBridge()
		self.fx = None
		self.fy = None
		self.cx = None
		self.cy = None
		self.depth_cutoff = 0 # initial depth cutoff in mm, adjusted dynamically per frame mm
		# sensor-data QoS (best effort) can receive from both reliable and best-effort camera publishers
		self.color_sub = Subscriber(self, Image, '/depth_cam/color/image_raw', qos_profile=qos_profile_sensor_data)
		self.depth_sub = Subscriber(self, Image, '/depth_cam/depth/image_raw', qos_profile=qos_profile_sensor_data)
		self.camera_info_sub = self.create_subscription(CameraInfo, '/depth_cam/color/camera_info', self.camera_info_callback, qos_profile_sensor_data)
		self.coord_pub = self.create_publisher(ImageCoord, '/imgCoord', 10)
		# Stamped detection used by the pickup sequencer (in the camera optical frame).
		self.cup_detection_pub = self.create_publisher(
			BlockDetection, '/cv4cups/cup_detections', 10)
		self.debug_pub = self.create_publisher(Image, '/cv4cups/debug_image', 10) # mask + center dot, view in rviz
		self.sync = ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=0.08)
		self.sync.registerCallback(self.listener_callback)

	def get_median_depth_m(self, depthImg, contour):
		mask = np.zeros(depthImg.shape, dtype=np.uint8)
		cv2.drawContours(mask, [contour], -1, 255, -1) # expects ONE contour; it gets wrapped in a list here
		kernel = np.ones((5, 5), dtype=np.uint8)
		mask = cv2.erode(mask, kernel, iterations=1)
		valid_depths = depthImg[(mask > 0) & (depthImg > 0)]
		if len(valid_depths) == 0:
			return None
		return float(np.median(valid_depths))*0.001 # median depth in meters (for nav2 purposes)

	def pixel_to_3d(self, u, v, z_m): # pixel + depth -> 3D point in the camera optical frame
		if None in (self.fx, self.fy, self.cx, self.cy):
			return None
		x = (u - self.cx) * z_m / self.fx
		y = (v - self.cy) * z_m / self.fy
		return x, y, z_m

	def listener_callback(self, color, depth):
		colorImg = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8') #3 channels for blue, green, and red
		depthImg = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough') #depth img in mm (16UC1)
		if colorImg.shape[:2] != depthImg.shape[:2]: # the red mask and depth mask only line up if depth is registered to color
			self.get_logger().warn(f'color {colorImg.shape[:2]} and depth {depthImg.shape[:2]} sizes differ, is depth_registration on?', throttle_duration_sec=5.0)
			return
		hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV) # hsv is apparently gods gift to cv so we are using this
		kernel = np.ones((25, 25), np.uint8) # size determines sensitivity to glare. adjust when testing on real cups
		red = cv2.inRange(hsv, (0, 90, 75), (20, 255, 255)) # grabs the first range of red with saturation in mind and nearly all brightness levels
		red2 = cv2.inRange(hsv, (150, 90, 75), (180, 255, 255)) # grabs second range of red with same constraints
		red_mask = cv2.bitwise_or(red, red2) # red and red, in COMBINATION
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)

		self.depth_cutoff = 0
		cups, single_cup = find_cups(red_mask, depthImg, self.depth_cutoff)
		iters = 0
		while len(cups) != 1 and iters < 100: # dynamic cutoff IS HERE!!!
			if len(cups) > 1:
				self.depth_cutoff -= 100 # too many cups, look closer
			else:
				self.depth_cutoff += 100 # no cups, look farther
			cups, single_cup = find_cups(red_mask, depthImg, self.depth_cutoff)
			iters += 1

		debugImg = cv2.cvtColor(single_cup, cv2.COLOR_GRAY2BGR) # the mask the cup search ended on
		if cups:
			point, contour = min(cups, key=lambda c: c[0][0]) # the one cup, or the leftmost if depth adj couldn't get it down to one
			debugImg = cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
		debug_msg = self.bridge.cv2_to_imgmsg(debugImg, encoding='bgr8')
		debug_msg.header = color.header # same timestamp and frame as the camera image it came from
		self.debug_pub.publish(debug_msg) # published every frame, even with no cup, so you can see what the mask is doing
		if not cups:
			return # still nothing after 5 tries
		depth_point = self.get_median_depth_m(depthImg, contour)
		if depth_point is None:
			return
		full_point = self.pixel_to_3d(point[0], point[1], depth_point) # full point in 3d camera optical frame
		if full_point is None:
			return
		full_point = coord_adjust(full_point)
		coord_msg = ImageCoord()
		coord_msg.x = float(full_point[0])
		coord_msg.y = float(full_point[1])
		coord_msg.z = float(full_point[2])
		self.coord_pub.publish(coord_msg) # legacy coordinate topic; keep existing consumers working

		# Reuse the captured camera stamp/frame so the sequencer can transform
		# cup coordinates to odom/base_footprint using TF2.
		cup_msg = BlockDetection()
		cup_msg.header = color.header
		cup_msg.color = 'red'  # cv4cups currently detects red cups only.
		cup_msg.position.x = float(full_point[0])
		cup_msg.position.y = float(full_point[1])
		cup_msg.position.z = float(full_point[2])
		self.cup_detection_pub.publish(cup_msg)

	def camera_info_callback(self, msg): # camera geom variables
		self.fx = msg.k[0]
		self.fy = msg.k[4]
		self.cx = msg.k[2]
		self.cy = msg.k[5]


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
