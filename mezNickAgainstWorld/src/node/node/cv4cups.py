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
	return results # returns a list of ((cx, cy), contour)


def find_cups(red_mask, depthImg, cutoff): # depth cut + contour search in one step so the retry loop stays short
	single_cup = frigginDepthElim(red_mask, depthImg, cutoff)
	single_cup = (single_cup > 0).astype(np.uint8) * 255 # cv2 hates binary maps for future functions so here we are
	return gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup), single_cup






class cv4cups(Node):
	def __init__(self):
		super().__init__('cv4cups')
		self.get_logger().info('cup time bih')
		self.bridge = CvBridge()
		self.fx = None
		self.fy = None
		self.cx = None
		self.cy = None
		self.tf = np.array([[-0.009,-0.097,0.995,0.256],[-1.0,0.002,-0.009,-0.015],[-0.001,-0.995,-0.097,0.142],[0.0,0.0,0.0,1.0]]) # from camera to base frame (echoed from ros w my scan pose)
		self.depth_cutoff = 0 # initial depth cutoff in mm, adjusted dynamically per frame mm
		self.color_sub = Subscriber(self, Image, '/depth_cam/color/image_raw', qos_profile=qos_profile_sensor_data)
		self.depth_sub = Subscriber(self, Image, '/depth_cam/depth/image_raw', qos_profile=qos_profile_sensor_data)
		self.camera_info_sub = self.create_subscription(CameraInfo, '/depth_cam/color/camera_info', self.camera_info_callback, qos_profile_sensor_data)
		self.coord_pub = self.create_publisher(ImageCoord, '/imgCoord', 10)
		self.cup_pub = self.create_publisher(BlockDetection, '/cv4cups/cup_detections', 10)
		self.debug_pub = self.create_publisher(Image, '/cv4cups/debug_image', 10) # mask + center dot, view in rviz
		self.sync = ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=0.08)
		self.sync.registerCallback(self.listener_callback)

	def get_median_depth_m(self, depthImg, contour):
		mask = np.zeros(depthImg.shape, dtype=np.uint8)
		cv2.drawContours(mask, [contour], -1, 255, -1) # expects ONE contour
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
	
	def coord_adjust(self, point):
		xyz = np.array([point[0], point[1], point[2], 1.0])
		xyz = self.tf @ xyz
		return [xyz[0], xyz[1], xyz[2]]

	def listener_callback(self, color, depth):
		colorImg = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8') #3 channels for blue, green, and red
		depthImg = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough') #depth img in mm (16UC1)
		hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV) # hsv is apparently gods gift to cv so we are using this
		kernel = np.ones((25, 25), np.uint8) # size determines sensitivity to glare. adjust when testing on real cups
		red = cv2.inRange(hsv, (0, 50, 50), (20, 255, 255)) # grabs the first range of red with saturation in mind and nearly all brightness levels
		red2 = cv2.inRange(hsv, (150, 50, 50), (180, 255, 255)) # grabs second range of red with same constraints
		red_mask = cv2.bitwise_or(red, red2) # red and red, in COMBINATION
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
		self.depth_cutoff = 0
		cups, single_cup = find_cups(red_mask, depthImg, self.depth_cutoff)
		iters = 0
		while len(cups) != 1 and iters < 100: # dynamic cutoff IS HERE!!!
			if len(cups) > 1:
				self.depth_cutoff -= 150 # too many cups, look closer
			else:
				self.depth_cutoff += 150 # no cups, look farther
			cups, single_cup = find_cups(red_mask, depthImg, self.depth_cutoff)
			iters += 1

		if cups:
			point, contour = min(cups, key=lambda c: c[0][0]) # the one cup, or the leftmost if depth adj couldn't get it down to one
			debugImg = colorImg.copy()
			cv2.drawContours(debugImg, [contour], -1, (0, 255, 0), 2)
			debugImg = cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
		if not cups:
			debugImg = colorImg.copy()
			debug_msg = self.bridge.cv2_to_imgmsg(debugImg, encoding='bgr8')
			self.debug_pub.publish(debug_msg)
			return
		debug_msg = self.bridge.cv2_to_imgmsg(debugImg, encoding='bgr8')
		debug_msg.header = color.header # same timestamp and frame as the camera image it came from
		self.debug_pub.publish(debug_msg) # published every frame, even with no cup, so you can see what the mask is doing
		depth_point = self.get_median_depth_m(depthImg, contour)
		if depth_point is None:
			return
		full_point = self.pixel_to_3d(point[0], point[1], depth_point) # full point in 3d camera optical frame
		if full_point is None:
			return
		# Publish 3D cup-center estimate in the actual camera optical frame.
		# The sequencer applies TF from this frame to map/odom/base_footprint.
		# Keep the older, manually transformed /imgCoord feed separately.
		# Assume 5 cm from visible surface to center along the camera ray.
		center_depth_m = depth_point + 0.05
		cup_point = self.pixel_to_3d(point[0], point[1], center_depth_m)
		if not color.header.frame_id or cup_point is None:
			self.get_logger().warn('Missing camera optical frame; cannot publish cup detection')
			return
		msg = BlockDetection()
		msg.header = color.header
		msg.color = 'red'
		msg.position.x = float(cup_point[0])
		msg.position.y = float(cup_point[1])
		msg.position.z = float(cup_point[2])
		self.cup_pub.publish(msg)
		full_point = self.coord_adjust(full_point)
		coord_msg = ImageCoord()
		coord_msg.x = float(full_point[0])
		coord_msg.y = float(full_point[1])
		coord_msg.z = float(full_point[2])
		self.coord_pub.publish(coord_msg) # legacy coordinate topic; keep existing consumers working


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
