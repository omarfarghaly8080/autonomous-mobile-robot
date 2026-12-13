import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from mct443_msgs.msg import LaneState


class LaneDetector(Node):
    """Simple black-tape lane detector.

    Assumes dark lane boundaries on a lighter floor (as in project description:
    black electrical tape lanes). Publishes lateral/heading error relative to
    image center for a single visible lane; controller can use lane index target.
    """

    def __init__(self):
        super().__init__('lane_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('lane_state_topic', '/perception/lane_state')
        self.declare_parameter('debug_image_topic', '/perception/lane_debug')
        self.declare_parameter('roi_top_ratio', 0.55)
        self.declare_parameter('black_threshold', 80)
        self.declare_parameter('min_contour_area', 200)
        self.declare_parameter('px_to_m', 0.00143)
        self.declare_parameter('lane_width_px_nominal', 280)

        self.bridge = CvBridge()
        image_topic = self.get_parameter('image_topic').value
        self.pub = self.create_publisher(LaneState, self.get_parameter('lane_state_topic').value, 10)
        self.debug_pub = self.create_publisher(Image, self.get_parameter('debug_image_topic').value, 10)
        self.sub = self.create_subscription(Image, image_topic, self.cb, 10)
        self.get_logger().info(f'Lane detector listening on {image_topic}')

    def cb(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = frame.shape[:2]
        roi_top = int(h * float(self.get_parameter('roi_top_ratio').value))
        roi = frame[roi_top:, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        thr = int(self.get_parameter('black_threshold').value)
        _, mask = cv2.threshold(blur, thr, 255, cv2.THRESH_BINARY_INV)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = float(self.get_parameter('min_contour_area').value)
        centers = []
        for c in contours:
            if cv2.contourArea(c) < min_area:
                continue
            m = cv2.moments(c)
            if m['m00'] == 0:
                continue
            cx = int(m['m10'] / m['m00'])
            centers.append(cx)

        centers.sort()
        out = LaneState()
        out.header = msg.header
        out.lane_detected = False
        out.confidence = 0.0

        debug = roi.copy()
        cv2.line(debug, (w // 2, 0), (w // 2, debug.shape[0]), (255, 0, 0), 1)

        lane_center_px = None
        if len(centers) >= 2:
            # pick the pair closest to image center; works for single and two-lane views
            img_center = w / 2.0
            best = None
            for i in range(len(centers) - 1):
                c1, c2 = centers[i], centers[i + 1]
                mid = 0.5 * (c1 + c2)
                score = abs(mid - img_center)
                if best is None or score < best[0]:
                    best = (score, c1, c2, mid)
            _, c1, c2, mid = best
            lane_center_px = mid
            cv2.line(debug, (int(c1), 0), (int(c1), debug.shape[0]), (0, 255, 0), 2)
            cv2.line(debug, (int(c2), 0), (int(c2), debug.shape[0]), (0, 255, 0), 2)
            cv2.line(debug, (int(mid), 0), (int(mid), debug.shape[0]), (0, 0, 255), 2)
            out.confidence = min(1.0, abs(c2 - c1) / float(self.get_parameter('lane_width_px_nominal').value))
        elif len(centers) == 1:
            # fallback: assume single boundary visible, offset by nominal half lane width
            c = centers[0]
            nominal = float(self.get_parameter('lane_width_px_nominal').value)
            lane_center_px = c + nominal / 2.0 if c < w / 2 else c - nominal / 2.0
            out.confidence = 0.4
            cv2.line(debug, (int(c), 0), (int(c), debug.shape[0]), (0, 255, 255), 2)

        if lane_center_px is not None:
            px_to_m = float(self.get_parameter('px_to_m').value)
            err_px = (w / 2.0) - lane_center_px  # positive => lane center is left of image center
            out.lane_detected = True
            out.lateral_error_m = float(err_px * px_to_m)
            # heading proxy from bottom-vs-top lane center shift
            top_band = mask[: max(1, mask.shape[0] // 3), :]
            bot_band = mask[max(1, 2 * mask.shape[0] // 3):, :]
            top_centers = self._band_centers(top_band, min_area)
            bot_centers = self._band_centers(bot_band, min_area)
            out.heading_error_rad = 0.0
            if top_centers and bot_centers:
                tc = np.mean(top_centers)
                bc = np.mean(bot_centers)
                out.heading_error_rad = float(np.arctan2((bc - tc), max(1.0, mask.shape[0] / 2.0)))
            out.curvature = 0.0

        self.pub.publish(out)
        dbg_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        dbg_msg.header = msg.header
        self.debug_pub.publish(dbg_msg)

    @staticmethod
    def _band_centers(band, min_area):
        contours, _ = cv2.findContours(band, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        pts = []
        for c in contours:
            if cv2.contourArea(c) < min_area:
                continue
            m = cv2.moments(c)
            if m['m00']:
                pts.append(m['m10'] / m['m00'])
        return pts


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
