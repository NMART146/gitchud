import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import cv2
import numpy as np
from rosbot_msgs.msg import BlockDetection
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from message_filters import Subscriber, ApproximateTimeSynchronizer
from geometry_msgs.msg import Point, PointStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point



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
		self.tf_buffer = Buffer()
		self.tf_listener = TransformListener(self.tf_buffer, self)
		self.pending_points = []
		self.info_frame = None
		self.create_timer(0.1, self.publish_points)
		self.info_size = None
		self.depth_cutoff = 0 # initial depth cutoff in mm, adjusted dynamically per frame mm
		self.color_sub = Subscriber(self, Image, '/depth_cam/color/image_raw', qos_profile=qos_profile_sensor_data)
		self.depth_sub = Subscriber(self, Image, '/depth_cam/depth/image_raw', qos_profile=qos_profile_sensor_data)
		self.camera_info_sub = self.create_subscription(CameraInfo, '/depth_cam/color/camera_info', self.camera_info_callback, qos_profile_sensor_data)
		self.coord_pub = self.create_publisher(BlockDetection, '/cv4cups/cup_detections', 10)
		self.debug_pub = self.create_publisher(Image, '/cv4cups/debug_image', 5) # mask + center dot, view in rviz
		self.sync = ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=0.08)
		self.sync.registerCallback(self.listener_callback)
		self.last_overlay_stamp = None
		self.preview_sub = self.create_subscription(Image, '/depth_cam/color/image_raw', self.preview_callback, qos_profile_sensor_data)

	def get_median_depth_m(self, depthImg, contour):
		mask = np.zeros(depthImg.shape, dtype=np.uint8)
		cv2.drawContours(mask, [contour], -1, 255, -1) # expects ONE contour
		kernel = np.ones((5, 5), dtype=np.uint8)
		mask = cv2.erode(mask, kernel, iterations=1)
		valid_depths = depthImg[(mask > 0) & (depthImg > 50) & (depthImg < 3000)]
		if len(valid_depths) == 0:
			return None
		return float(np.median(valid_depths))*0.001 # median depth in meters (for nav2 purposes)

	def pixel_to_3d(self, u, v, z_m): # pixel + depth -> 3D point in the camera optical frame
		if None in (self.fx, self.fy, self.cx, self.cy) or self.fx <= 0 or self.fy <= 0:
			return None
		x = (u - self.cx) * z_m / self.fx
		y = (v - self.cy) * z_m / self.fy
		return x, y, z_m
	
	def publish_points(self):
		now = self.get_clock().now()
		pending = []
		for point in self.pending_points:
			stamp = Time.from_msg(point.header.stamp, clock_type=now.clock_type)
			if stamp.nanoseconds == 0 or (now - stamp).nanoseconds > 3000000000:
				continue
			try:
				transform = self.tf_buffer.lookup_transform('base_footprint', point.header.frame_id, stamp)
				xyz = do_transform_point(point, transform).point
			except TransformException as error:
				pending.append(point)
				self.get_logger().warn(f'Camera TF unavailable: {error}', throttle_duration_sec=2.0)
				continue
			origin = transform.transform.translation
			angle = np.arctan2(xyz.y - origin.y, xyz.x - origin.x)
			xyz.x += float(0.037 * np.cos(angle))
			xyz.y += float(0.037 * np.sin(angle))
			if not np.all(np.isfinite([xyz.x, xyz.y, xyz.z])):
				continue
			msg = BlockDetection()
			msg.position = xyz
			msg.header = Header(stamp=point.header.stamp, frame_id='base_footprint')
			msg.color = 'red'
			self.coord_pub.publish(msg)
		self.pending_points = pending[-200:]

	def listener_callback(self, color, depth):
		try:
			colorImg = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8')
			depthImg = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
		except (CvBridgeError, ValueError, TypeError) as exc:
			self.get_logger().warn(str(exc), throttle_duration_sec=5.0)
			return
		if colorImg.ndim != 3 or colorImg.shape[2] != 3 or colorImg.size == 0:
			return
		if depth.encoding not in ('16UC1', 'mono16', '32FC1'):
			return
		if depth.encoding == '32FC1':
			depthImg = depthImg * 1000.0
		if depthImg.shape != colorImg.shape[:2]:
			self.get_logger().warn('Registered depth and color dimensions differ', throttle_duration_sec=5.0)
			return
		depthImg = np.where(np.isfinite(depthImg), depthImg, 0)
		hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV) # hsv is apparently gods gift to cv so we are using this
		kernel = np.ones((25, 25), np.uint8) # size determines sensitivity to glare. adjust when testing on real cups
		red = cv2.inRange(hsv, (0, 50, 50), (20, 255, 255)) # grabs the first range of red with saturation in mind and nearly all brightness levels
		red2 = cv2.inRange(hsv, (150, 50, 50), (180, 255, 255)) # grabs second range of red with same constraints
		red_mask = cv2.bitwise_or(red, red2) # red and red, in COMBINATION
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
		cups, _ = find_cups(red_mask, depthImg, 3000)
		candidates = [(self.get_median_depth_m(depthImg, c), p, c) for p, c in cups if cv2.contourArea(c) >= 100]
		candidates = [c for c in candidates if c[0] is not None and 0.05 < c[0] < 3.0]
		cups = [(p, c) for _, p, c in sorted(candidates, key=lambda item: item[0])]

		debugImg = colorImg.copy()
		for point, contour in cups:
			cv2.drawContours(debugImg, [contour], -1, (0, 255, 0), 2)
			cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
		self.publish_debug(debugImg, color.header)
		self.last_overlay_stamp = self.get_clock().now()
		if self.info_size != (color.width, color.height):
			return
		if not self.info_frame or self.info_frame != color.header.frame_id or not self.info_frame.endswith('_optical_frame'):
			self.get_logger().warn(f'Color image and CameraInfo optical frames invalid or inconsistent: {color.header.frame_id}, {self.info_frame}', throttle_duration_sec=5.0)
			return
		for depth_point, point, contour in candidates:
			full_point = self.pixel_to_3d(point[0], point[1], depth_point)
			if full_point is None:
				continue
			self.pending_points.append(PointStamped(header=color.header, point=Point(x=float(full_point[0]), y=float(full_point[1]), z=float(full_point[2]))))
		self.pending_points = self.pending_points[-200:]


	def publish_debug(self, image, header):
		image = np.ascontiguousarray(image, dtype=np.uint8)
		image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
		msg = Image(height=image.shape[0], width=image.shape[1], encoding='rgb8', is_bigendian=0, step=image.shape[1]*3, data=image.tobytes())
		msg.header = header
		self.debug_pub.publish(msg)

	def preview_callback(self, msg):
		if self.last_overlay_stamp is not None and (self.get_clock().now() - self.last_overlay_stamp).nanoseconds < 500000000:
			return
		try:
			image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
			self.publish_debug(image, msg.header)
		except (CvBridgeError, ValueError, TypeError, cv2.error) as exc:
			self.get_logger().warn(str(exc), throttle_duration_sec=5.0)

	def camera_info_callback(self, msg): # camera geom variables
		self.info_frame = msg.header.frame_id
		self.info_size = (msg.width, msg.height)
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
