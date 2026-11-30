import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from msgs.msg import ImageCoord



def frigginDepthElim(red_mask, depthImg):
	cutoff = 100 # dist cuttoff in mm (will adjust later, once we get it detecting a single cup, because multiple cup routine will have increased necessary depth as routine goes on)
	depth_mask = np.where(depthImg < cutoff, 1, 0).astype(np.uint8) # binary mask of pixels where depth is below cutoff
	single_cup = cv2.bitwise_and(red_mask, red_mask, mask=depth_mask) # bitwised & op to single out one cup
	return single_cup


def gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup):
	contours, _ = cv2.findContours(single_cup, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE) # blob contours
	if contours: # checks if contours are returned, if not we should add a repositioning routine and try again
		largest_contour = max(contours, key=cv2.contourArea) # largest cup of all the cups, aka cupboy
		M = cv2.moments(largest_contour)
		if M["m00"] != 0:
			cx = int(M["m10"] / M["m00"]) # centroid of x
			cy = int(M["m01"] / M["m00"]) # centroid of y
			return (cx, cy)
	return None



class cv4cups(Node):
	def __init__(self):
		super().__init__('cv4cups')
		self.get_logger().info('cup time bih')
		self.subscription = self.create_subscription(RGBD, '/camera/rgbd', self.listener_callback, 10)
		self.publisher_ = self.create_publisher(ImageCoord, '/imgCoord', 10)

	def listener_callback(self, msg):
		colorImg = self.bridge.imgmsg_to_cv2(msg.rgb, desired_encoding='bgr8') #3 channels for blue, green, and red. Idk the camera size so we gotta generalize
		depthImg = self.bridge.imgmsg_to_cv2(msg.depth, desired_encoding='passthrough') #depth img in mm (16bit i think)
		hsv = cv2.cvtColor(colorImg, cv2.COLOR_BGR2HSV) # hsv is apparently gods gift to cv so we are using this
		kernel = np.ones((15, 15), np.uint8) # size determines sensitivity to glare. adjust when testing on real cups
		red = cv2.inRange(hsv, (0, 200, 50), (10, 255, 255)) # grabs the first range of red with saturation in mind and nearly all brightness levels
		red2 = cv2.inRange(hsv, (160, 200, 50), (180, 255, 255)) # grabs second range of red with same constraints
		red_mask = cv2.bitwise_or(red, red2) # red and red, in COMBINATION
		red_mask = cv2.GaussianBlur(red_mask, (5, 5), 0) # possibly hinders detection, possibly smooths out glare, idk really
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
		red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
		single_cup = frigginDepthElim(red_mask, depthImg) # mask with a predetermined depth cuttoff to single out a cup hopefully, and I'll add dynamic depth cuttoff
		single_cup = (single_cup > 0).astype(np.uint8) * 255 # cv2 hates binary maps for future functions so here we are
		point = gaussianLaplacianEulerianPointRelocationProgramForAmerica(single_cup) # finds the rough center of the single cup
		debugImg = single_cup.copy() # this was just so i could save the image during testing
		debugImg = cv2.cvtColor(single_cup, cv2.COLOR_GRAY2BGR)
		debugImg = cv2.circle(debugImg, point, 5, (255, 0, 0), 3)
		depth_point = depthImg[point[1], point[0]] # depth of point from cam in mm
		full_point = (point[0], point[1], depth_point) # full point in 3d space
		self.publisher_.publish(full_point)
		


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
