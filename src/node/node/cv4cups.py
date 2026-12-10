import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from rosbot_msgs.msg import ImageCoord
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
                
	return results # Returns a list of ((cx, cy), contour) tuples

def coord_adjust(point):
	x = point[0]
	y = point[1]
	radius = 0.05 # filler value for cup radius
	angle = np.arctan2(point[1], point[0])
	x_adj = x+radius*np.cos(angle)
	y_adj = y+radius*np.sin(angle)
	point[0] = x_adj
	point[1] = y_adj
	point[2] = point[2]
	return point



class cv4cups(Node):
	def __init__(self):
		super().__init__('cv4cups')
		self.get_logger().info('cup time bih')
		self.bridge = CvBridge()
		self.fx = None
		self.fy = None
		self.cx = None
		self.cy = None
		self.depth_cutoff = 1500 # initial depth cutoff in mm, will be adjusted dynamically later
		self.color_sub = Subscriber(self, Image, '/depth_cam/color/image_raw')
		self.depth_sub = Subscriber(self, Image, '/depth_cam/depth/image_raw')
		self.camera_info_sub = self.create_subscription(CameraInfo, '/depth_cam/color/camera_info', self.camera_info_callback, 10)
		self.coord_pub = self.create_publisher(ImageCoord, '/imgCoord', 10)
		self.sync = ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=0.08)
		self.sync.registerCallback(self.listener_callback)

	def get_median_depth_m(self, depthImg, contour):
		mask = np.zeros(depthImg.shape, dtype=np.uint8)
		cv2.drawContours(mask, [contour], -1, 255, -1)
		kernel = np.ones((5, 5), dtype=np.uint8)
		mask = cv2.erode(mask, kernel, iterations=1)
		valid_depths = depthImg[(mask > 0) & (depthImg > 0)]
		if len(valid_depths) == 0:
			return None
		return float(np.median(valid_depths))*0.001 # median depth in meters (for nav2 purposes)

	def pixel_to_3d(self, u, v, z_m): # from camera frame to base link frame
		if None in (self.fx, self.fy, self.cx, self.cy):
			return None
		x = (u - self.cx) * z_m / self.fx
		y = (v - self.cy) * z_m / self.fy
		return x, y, z_m

	def listener_callback(self, color, depth):
		colorImg = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8') #3 channels for blue, green, and red. Idk the camera size so we gotta generalize
		depthImg = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough') #depth img in mm (16bit i think)
		hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV) # hsv is apparently gods gift to cv so we are using this
		kernel = np.ones((15, 15), np.uint8) # size determines sensitivity to glare. adjust when testing on real cups
		red = cv2.inRange(hsv, (0, 100, 50), (10, 255, 255)) # grabs the first range of red with saturation in mind and nearly all brightness levels
		red2 = cv2.inRange(hsv, (160, 100, 50), (180, 255, 255)) # grabs second range of red with same constraints
		red_mask = cv2.bitwise_or(red, red2) # red and red, in COMBINATION
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
		single_cup = frigginDepthElim(red_mask, depthImg, self.depth_cutoff) # mask with a predetermined depth cuttoff to single out a cup hopefully, and I'll add dynamic depth cuttoff
		single_cup = (single_cup > 0).astype(np.uint8) * 255 # cv2 hates binary maps for future functions so here we are
		point, contour = gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup) # finds the rough center of the single cup
		one_cup = 0
		iters = 0
		self.depth_cutoff = 1500
		while one_cup == 0 and iters < 5: # dynamic cutoff IS HERE!!!
			if len(point) > 1:
				self.depth_cutoff -= 50
				single_cup = frigginDepthElim(red_mask, depthImg, self.depth_cutoff)
				single_cup = (single_cup > 0).astype(np.uint8)*255
				point, contour = gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup)
				iters += 1
			elif len(point) < 1:
				self.depth_cutoff += 50
				single_cup = frigginDepthElim(red_mask, depthImg, self.depth_cutoff)
				single_cup = (single_cup > 0).astype(np.uint8)*255
				point, contour = gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup)
				iters += 1
			else:
				one_cup = 1
				break
		if one_cup == 0:
			i = min(enumerate(point), key=lambda x: x[1][0]) # isolates the leftmost point index if one cup cant be found with depth adj
			point = point[i]
			contour = [contour[i]]
			
		if point is None:
			return
		debugImg = single_cup.copy() # this was just so i could save the image during testing
		debugImg = cv2.cvtColor(single_cup, cv2.COLOR_GRAY2BGR)
		debugImg = cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
		depth_point = self.get_median_depth_m(depthImg, contour)
		if depth_point is None:
			return
		full_point = self.pixel_to_3d(point[0], point[1], depth_point) # full point in 3d camera space
		if full_point is None:
			return
		full_point = coord_adjust(full_point)
		coord_msg = ImageCoord()
		coord_msg.x = float(full_point[0])
		coord_msg.y = float(full_point[1])
		coord_msg.z = float(full_point[2])
		self.coord_pub.publish(coord_msg) # coord of cup according to base link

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
