import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from msgs.msg import ImageCoord



def houghJohnson(red):
	redSmooth = cv2.GaussianBlur(red,(5,5),1.2)#reduces noise and texture for pure color contrast
	redEdge = cv2.Canny(redSmooth,40,100)#finds edges and categorizes whether or not they are strong enough to keep or weak enough to drop. Thresholds can be adjusted
	lines =cv2.HoughLinesP(redEdge, rho=1, theta=np.pi/180, threshold=50, minLineLength=40, maxLineGap=10)#gets the cup lines (possible problems can appear if cups are too close together)
	return lines

def lineElim(lines,depth):
	N = lines.shape(0)#number of lines
	N_left = N #number left after elimination

	#while N_left > 2:
	return lines #replace once you figure out how to do this fnc
        
def gaussianLaplacianEulerianPointRelocationProgramForAmerica(points):
	highX = max(points[0,0,0],points[1,0,0])
	lowX = min(points[0,0,0],points[1,0,0])
	midX = highX-lowX
	midY = max(points[0,0,1],points[0,0,3])-min(points[0,0,1],points[0,0,3])
	return midX,midY



class cv4cups(Node):
	def __init__(self):
		super().__init__('cv4cups')
		self.get_logger().info('cup time bih')
		self.subscription = self.create_subscription(RGBD, '/camera/rgbd', self.listener_callback, 10)
		self.publisher_ = self.create_publisher(ImageCoord, '/imgCoord', 10)

    def listener_callback(self, msg):
        colorImg = self.bridge.imgmsg_to_cv2(msg.rgb, desired_encoding='bgr8') #3 channels for blue, green, and red. Idk the camera size so we gotta generalize
		depthImg = self.bridge.imgmsg_to_cv2(msg.depth, desired_encoding='passthrough') #16 bit array in mm
		gray = cv2.cvtColor(cv_color, cv2.COLOR_BGR2GRAY) #grayscale cuz its useful
		redImg = colorImg[:,:,2] #red channel
		greenImg = colorImg[:,:,1] #green channel
		lines = houghJohnson(redImg) #finds lines in red channel
		cupLines = lineElim(lines,depthImg) #eliminates bad candidates
		centerPoint = ImageCoord()
		centerPoint.imgCoord = gaussianLaplacianEulerianPointRelocationProgramForAmerica(cupLines)
		self.publisher_.publish(centerPoint)
		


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
