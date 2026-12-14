import os
import time
from datetime import datetime

import cv2
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO

from auv_vision.mission_format import (DEFAULT_COLOUR, drum_colour, make_object,
                                       mission_message, normalise_box)


class VisionDetector(Node):
    def __init__(self):
        super().__init__('vision_detector')
        self.declare_parameter('model', 'gate_v2_480x640_ncnn_model')
        self.declare_parameter('conf', 0.5)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('cam', 'front')
        # YOLO classes that go to the mission (others, e.g. ball and pole, are left out)
        self.declare_parameter('mission_classes', 'Gate,drum')
        # overlay + recording
        self.declare_parameter('record', False)             # true = save the overlay video
        self.declare_parameter('record_dir', '~/auv_videos')
        self.declare_parameter('record_fps', 7.0)           # about the detector speed
        self.declare_parameter('centre_tol', 0.15)          # |cx| or |cy| below this = centred
        self.declare_parameter('gate_close_w', 0.7)         # gate this wide = close, go through
        # drum colour check (HSV), tune at the pool
        for k, v in DEFAULT_COLOUR.items():
            self.declare_parameter('drum_' + k, v)

        name = self.get_parameter('model').value
        path = os.path.join(get_package_share_directory('auv_vision'), 'models', name)
        self.get_logger().info(f'Loading model: {path}')
        self.model = YOLO(path, task='detect')
        self.bridge = CvBridge()

        # one topic per class, made from the class names inside the model
        self.class_pubs = {}
        for cls_name in self.model.names.values():
            topic = '/vision/' + cls_name.lower().replace(' ', '_')
            self.class_pubs[cls_name] = self.create_publisher(Detection2DArray, topic, 10)
            self.get_logger().info(f'{cls_name} -> {topic}')

        # all YOLO boxes together, in pixels (renamed from /vision/detections)
        self.all_pub = self.create_publisher(Detection2DArray, '/vision/boxes', 10)
        # what the mission node reads: JSON text, every frame, even when empty
        self.mission_pub = self.create_publisher(String, '/vision/detections', 10)
        # camera image with boxes drawn (only made when someone is watching it)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', 1)

        self.get_logger().info('Mission format -> /vision/detections (std_msgs/String JSON)')

        # depth=1: always work on the newest frame, never on old queued ones
        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.on_image, qos)

        # stats, printed every 2 s
        self.frames = 0
        self.infer_time = 0.0
        self.best = {}
        self.sent = {}
        self.last_fps = 0.0
        self.writer = None
        self.video_path = None
        self.create_timer(2.0, self.report)

    def colour_params(self):
        return {k: self.get_parameter('drum_' + k).value for k in DEFAULT_COLOUR}

    def make_detection(self, box, cls_name, header):
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        det = Detection2D()
        det.header = header
        det.bbox.center.position.x = (x1 + x2) / 2.0
        det.bbox.center.position.y = (y1 + y2) / 2.0
        det.bbox.size_x = x2 - x1
        det.bbox.size_y = y2 - y1
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = cls_name
        hyp.hypothesis.score = float(box.conf)
        det.results.append(hyp)
        return det

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        img_h, img_w = frame.shape[:2]
        conf = self.get_parameter('conf').value
        cam = self.get_parameter('cam').value
        wanted = {c.strip() for c in self.get_parameter('mission_classes').value.split(',')}
        colour_p = None

        t0 = time.monotonic()
        # run with a low threshold so we can see the best score, then filter by conf
        result = self.model(frame, conf=min(conf, 0.1),
                            imgsz=self.get_parameter('imgsz').value,
                            verbose=False)[0]
        self.infer_time += time.monotonic() - t0
        self.frames += 1

        per_class = {cls_name: [] for cls_name in self.class_pubs}
        all_out = Detection2DArray()
        all_out.header = msg.header
        mission_objs = []
        drum_tags = []   # (x1, y1, text) drawn on the debug image

        for box in result.boxes:
            cls_name = result.names[int(box.cls)]
            score = float(box.conf)
            self.best[cls_name] = max(self.best.get(cls_name, 0.0), score)
            if score < conf:
                continue
            det = self.make_detection(box, cls_name, msg.header)
            per_class[cls_name].append(det)
            all_out.detections.append(det)

            if cls_name not in wanted:
                continue
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            label = cls_name.lower().replace(' ', '_')
            if label == 'drum':
                if colour_p is None:
                    colour_p = self.colour_params()
                colour = drum_colour(frame, x1, y1, x2, y2, colour_p)
                label = f'drum_{colour}' if colour else 'drum'   # plain 'drum' = colour unsure
                drum_tags.append((int(x1), int(y2), label))
            cx, cy, w, h = normalise_box(x1, y1, x2, y2, img_w, img_h)
            mission_objs.append(make_object(label, cam, cx, cy, w, h, score))
            self.sent[label] = self.sent.get(label, 0) + 1

        # publish a class topic only when that object is seen
        for cls_name, dets in per_class.items():
            if dets:
                out = Detection2DArray()
                out.header = msg.header
                out.detections = dets
                self.class_pubs[cls_name].publish(out)

        if all_out.detections:
            self.all_pub.publish(all_out)

        # mission message every frame: an empty list means "looked, saw nothing"
        self.mission_pub.publish(String(data=mission_message(mission_objs)))

        recording = self.get_parameter('record').value
        watching = self.debug_pub.get_subscription_count() > 0
        if not recording and self.writer is not None:
            self.stop_recording()
        if watching or recording:
            kept = result[result.boxes.conf >= conf]
            img = kept.plot()
            for x, y, text in drum_tags:
                cv2.putText(img, text, (x, min(y + 22, img_h - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            self.draw_guide(img, mission_objs, recording)
            if watching:
                out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
                out.header = msg.header
                self.debug_pub.publish(out)
            if recording:
                self.record_frame(img)

    # ---------- overlay: image centre, gate centre, where to move ----------
    def draw_guide(self, img, mission_objs, recording):
        h, w = img.shape[:2]
        mx, my = w // 2, h // 2
        tol = self.get_parameter('centre_tol').value
        close_w = self.get_parameter('gate_close_w').value
        font = cv2.FONT_HERSHEY_SIMPLEX

        def text(t, x, y, colour, scale=0.6, thick=2):
            (tw, th), _ = cv2.getTextSize(t, font, scale, thick)
            cv2.rectangle(img, (x - 3, y - th - 5), (x + tw + 3, y + 5), (0, 0, 0), -1)
            cv2.putText(img, t, (x, y), font, scale, colour, thick)

        # image centre: crosshair + the 'centred' zone
        zx, zy = int(tol * w / 2), int(tol * h / 2)
        cv2.rectangle(img, (mx - zx, my - zy), (mx + zx, my + zy), (255, 255, 255), 1)
        cv2.line(img, (mx - 20, my), (mx + 20, my), (255, 255, 255), 2)
        cv2.line(img, (mx, my - 20), (mx, my + 20), (255, 255, 255), 2)

        gates = [o for o in mission_objs if o['label'] == 'gate']
        if not gates:
            text('NO GATE -> SEARCH', 10, h - 15, (0, 165, 255), 0.8)
        else:
            g = max(gates, key=lambda o: o['w'] * o['h'])
            gx = int((g['cx'] + 1.0) / 2.0 * w)
            gy = int((g['cy'] + 1.0) / 2.0 * h)
            cv2.line(img, (mx, my), (gx, gy), (0, 255, 255), 2)
            cv2.circle(img, (gx, gy), 8, (0, 0, 255), -1)
            turn = ('TURN RIGHT' if g['cx'] > tol else
                    'TURN LEFT' if g['cx'] < -tol else 'HEADING OK')
            dive = ('GO DOWN' if g['cy'] > tol else
                    'GO UP' if g['cy'] < -tol else 'DEPTH OK')
            near = 'CLOSE -> GO THROUGH' if g['w'] >= close_w else 'GO FORWARD'
            text(f"gate cx={g['cx']:+.2f} cy={g['cy']:+.2f} w={g['w']:.2f} conf={g['conf']:.2f}",
                 10, h - 50, (255, 255, 255), 0.55, 1)
            ok = (0, 255, 0)
            todo = (0, 255, 255)
            text(turn, 10, h - 15, ok if turn == 'HEADING OK' else todo, 0.75)
            text(dive, 200, h - 15, ok if dive == 'DEPTH OK' else todo, 0.75)
            text(near, 360, h - 15, ok if near.startswith('CLOSE') else todo, 0.75)

        # top line: speed, time, recording dot
        text(f"{self.last_fps:.1f} FPS  {datetime.now().strftime('%H:%M:%S')}",
             10, 25, (255, 255, 255), 0.55, 1)
        if recording:
            cv2.circle(img, (w - 70, 20), 8, (0, 0, 255), -1)
            text('REC', w - 55, 27, (0, 0, 255), 0.6)

    # ---------- recording ----------
    def record_frame(self, img):
        if self.writer is None:
            folder = os.path.expanduser(self.get_parameter('record_dir').value)
            os.makedirs(folder, exist_ok=True)
            name = datetime.now().strftime('gate_%Y%m%d_%H%M%S.avi')
            self.video_path = os.path.join(folder, name)
            h, w = img.shape[:2]
            fps = float(self.get_parameter('record_fps').value)
            self.writer = cv2.VideoWriter(self.video_path,
                                          cv2.VideoWriter_fourcc(*'MJPG'), fps, (w, h))
            if not self.writer.isOpened():
                self.get_logger().error(f'Cannot write video to {self.video_path}')
                self.writer = None
                return
            self.get_logger().info(f'RECORDING -> {self.video_path}')
        self.writer.write(img)

    def stop_recording(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
            self.get_logger().info(f'Recording saved: {self.video_path}')

    def destroy_node(self):
        self.stop_recording()
        super().destroy_node()

    def report(self):
        if self.frames == 0:
            self.get_logger().warn('No camera frames received on /camera/image_raw')
            return
        fps = self.frames / 2.0
        self.last_fps = fps
        ms = 1000.0 * self.infer_time / self.frames
        best = ', '.join(f'{k} {v:.2f}' for k, v in sorted(self.best.items())) or 'nothing'
        sent = ', '.join(f'{k} x{v}' for k, v in sorted(self.sent.items())) or 'nothing'
        self.get_logger().info(
            f'{fps:.1f} FPS | {ms:.0f} ms/frame | best: {best} | to mission: {sent}')
        self.frames = 0
        self.infer_time = 0.0
        self.best = {}
        self.sent = {}


def main():
    rclpy.init()
    node = VisionDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()