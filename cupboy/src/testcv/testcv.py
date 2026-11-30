import cv2
import numpy as np


def houghJohnson(red):
    redSmooth = cv2.GaussianBlur(red, (5, 5), 1.2)  # reduces noise and texture for pure color contrast
    redEdge = cv2.Canny(redSmooth, 40, 100)  # finds edges and categorizes strong vs. weak
    lines = cv2.HoughLinesP(
        redEdge,
        rho=1,
        theta=np.pi / 180,
        threshold=50,
        minLineLength=40,
        maxLineGap=10,
    )
    return lines


def lineElim(lines, depth):
    if lines is None:
        return None
    N = lines.shape[0]  # fixed: .shape is a tuple attribute, not a method .shape()
    N_left = N  # number left after elimination

    # while N_left > 2:
    return lines  # replace once you figure out how to do this fnc


def gaussianLaplacianEulerianPointRelocationProgramForAmerica(points):
    # Note: subtracting (high - low) gives the distance/span, not the midpoint.
    # Use (highX + lowX) / 2 if you want the actual center pixel coordinate.
    highX = max(points[0, 0, 0], points[1, 0, 0])
    lowX = min(points[0, 0, 0], points[1, 0, 0])
    midX = highX - lowX
    midY = max(points[0, 0, 1], points[0, 0, 3]) - min(points[0, 0, 1], points[0, 0, 3])
    return int(midX), int(midY)


def process_local_image(image_path, depth_path=None):
    # 1. Load RGB image (replaces msg.rgb + imgmsg_to_cv2)
    colorImg = cv2.imread(image_path)
    if colorImg is None:
        raise FileNotFoundError(f"Could not load image at: {image_path}")

    # 2. Load or mock 16-bit depth image in mm (replaces msg.depth)
    if depth_path is not None:
        depthImg = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
    else:
        depthImg = np.zeros((colorImg.shape[0], colorImg.shape[1]), dtype=np.uint16)

    # 3. Core CV pipeline
    gray = cv2.cvtColor(colorImg, cv2.COLOR_BGR2GRAY)  # fixed typo: cv_color -> colorImg
    redImg = colorImg[:, :, 2]  # red channel
    greenImg = colorImg[:, :, 1]  # green channel

    lines = houghJohnson(redImg)
    cupLines = lineElim(lines, depthImg)

    # 4. Visualize results (replaces publishing ImageCoord)
    debugImg = colorImg.copy()

    if cupLines is not None:
        for line in cupLines:
            x1, y1, x2, y2 = line[0]
            cv2.line(debugImg, (x1, y1), (x2, y2), (0, 255, 0), 2)

        if len(cupLines) >= 2:
            centerPoint = gaussianLaplacianEulerianPointRelocationProgramForAmerica(cupLines)
            print(f"Published ImageCoord: {centerPoint}")
            cv2.circle(debugImg, centerPoint, radius=6, color=(255, 0, 0), thickness=-1)
        else:
            print(f"Only {len(cupLines)} line(s) detected; need at least 2 to compute centerPoint.")
    else:
        print("No lines detected by HoughLinesP.")

    # Save output to disk (most reliable way to inspect images in WSL)
    cv2.imwrite("output_debug.jpg", debugImg)
    print("Saved visualization to output_debug.jpg")

    # Optional: works if WSLg / X11 forwarding is configured in your Conda env
    # cv2.imshow("Cup Detection Debug", debugImg)
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()


if __name__ == "__main__":
    process_local_image("test_cup.jpg")