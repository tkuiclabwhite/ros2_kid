#!/usr/bin/env python3
# coding=utf-8
"""
sp_yolo_node：短跑(sp)專用的 YOLO 藍紅球辨識節點

資料流：
    /camera1/image_raw (sensor_msgs/Image)
        → 縮成 320x240（跟 imageprocess/image.py 色模同一個座標系）
        → YOLO (.engine) 推論，只有一個類別：整顆藍紅球
        → 長寬比檢查：寬/高 不在 [aspect_min, aspect_max] 的框丟掉（不像球）
        → 從剩下的框挑面積最大的一顆
        → 發布 /sp/ball (std_msgs/String, JSON)

/sp/ball 內容（每次推論都發，沒看到球也發 found=false）：
    {
      "stamp":    {"sec": int, "nanosec": int},   # 原始影像的 header 時間
      "found":    bool,
      "bbox":     [x, y, w, h],                   # 320x240 座標，左上角 + 寬高
      "centroid": [cx, cy],
      "area":     int,                            # bbox 面積 w*h
      "ratio":    float,                          # 選中的球的 寬/高
      "conf":     float,
      "num":      int,                            # 通過長寬比檢查的框數
      "rejected": int,                            # 被長寬比檢查丟掉的框數
      "fps":      float,
      "width": 320, "height": 240
    }

判讀：
    found=true             → 正常，看到球
    num=0, rejected=0      → YOLO 沒框到任何東西（球不在畫面 / 模型沒認出來）
    num=0, rejected>=1     → 有框到東西但形狀不合格
                             （框貼邊 → 頭沒追上球被切掉；框在中間又扁長 → 布條之類的誤判）

啟動：
    ros2 run strategy sp_yolo
    ros2 run strategy sp_yolo --ros-args -p model_path:=/path/sp_best.engine -p conf:=0.4
    ros2 run strategy sp_yolo --ros-args -p show_image:=true          # 開除錯視窗（需接螢幕）
    ros2 run strategy sp_yolo --ros-args -p draw_web:=false           # 不在網頁 Image 畫面畫框
    ros2 run strategy sp_yolo --ros-args -p aspect_min:=0.7 -p aspect_max:=1.4
    ros2 run strategy sp_yolo --ros-args -p aspect_check:=false       # 關閉長寬比檢查

驗證：
    ros2 topic hz /sp/ball
    ros2 topic echo /sp/ball
"""

import json
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from tku_msgs.msg import DrawImage

os.environ.setdefault('YOLO_VERBOSE', 'False')
from ultralytics import YOLO  # noqa: E402


DEFAULT_MODEL = '/home/iclab/ros2_kid/src/strategy/strategy/sp/best11.engine'

# 網頁畫框用的編號（DrawImage.cnt）
DRAW_CNT_BALL = 20                 # 綠框：選中的球；21~23：紅框（被丟掉的框）
MAX_REJECT_DRAW = 3
HIDDEN_BOX = (-10, -10, -10, -10)  # 畫在畫面外 = 隱藏


class SpYoloNode(Node):

    def __init__(self):
        super().__init__('sp_yolo_node')

        # -------------------- 參數 --------------------
        self.declare_parameter('model_path', DEFAULT_MODEL)
        self.declare_parameter('image_topic', '/camera1/image_raw')
        self.declare_parameter('output_topic', '/sp/ball')
        self.declare_parameter('img_w', 320)
        self.declare_parameter('img_h', 240)
        self.declare_parameter('imgsz', 320)        # 必須跟匯出 engine 時的 imgsz 相同
        self.declare_parameter('conf', 0.4)         # 低於此信心度的框直接丟掉
        self.declare_parameter('period', 0.03)      # 推論 timer 週期（秒），實際 fps 受推論速度限制
        self.declare_parameter('show_image', False) # 機器人上通常沒螢幕，除錯時才開
        # 在網頁 Image 畫面上畫框（發到 /drawimage，跟 API.drawImageFunction 同一個 topic）
        # 綠框 = 選中的球；紅框 = 被長寬比檢查丟掉的框（最多畫 MAX_REJECT_DRAW 個）
        self.declare_parameter('draw_web', True)
        # 長寬比檢查：球的框應接近正方形，寬/高 超出範圍視為誤判（例如藍紅布條）
        # 範圍可用標註資料算出來（取 1%~99% 再往外留約 15%）
        self.declare_parameter('aspect_check', False)
        self.declare_parameter('aspect_min', 0.6)   # 寬/高 下限
        self.declare_parameter('aspect_max', 1.6)   # 寬/高 上限

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.model_path = str(gp('model_path'))
        self.image_topic = str(gp('image_topic'))
        self.output_topic = str(gp('output_topic'))
        self.img_w = int(gp('img_w'))
        self.img_h = int(gp('img_h'))
        self.imgsz = int(gp('imgsz'))
        self.conf = float(gp('conf'))
        self.show_image = bool(gp('show_image'))
        self.draw_web = bool(gp('draw_web'))
        self.aspect_check = bool(gp('aspect_check'))
        self.aspect_min = float(gp('aspect_min'))
        self.aspect_max = float(gp('aspect_max'))
        period = float(gp('period'))

        # -------------------- 載入模型 + 預熱 --------------------
        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(f'[sp_yolo] 找不到模型：{self.model_path}')

        self.get_logger().info(f'[sp_yolo] 載入模型：{self.model_path}')
        self.model = YOLO(self.model_path, task='detect')

        # engine 第一次推論會比較慢，先用黑圖跑一次
        dummy = np.zeros((self.img_h, self.img_w, 3), dtype=np.uint8)
        self.model.predict(dummy, imgsz=self.imgsz, conf=self.conf, verbose=False)
        self.get_logger().info(f'[sp_yolo] 預熱完成，classes = {self.model.names}')

        # -------------------- ROS 介面 --------------------
        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_stamp = (0, 0)
        self.last_done_stamp = None   # 避免同一幀推論兩次

        # sensor_data QoS（best effort）：不管相機發布端是 reliable 還是 best effort 都接得到
        self.create_subscription(Image, self.image_topic, self.image_callback,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(String, self.output_topic, 10)
        self.draw_pub = self.create_publisher(DrawImage, '/drawimage', 10)
        self.last_draw = {}   # cnt → 上次送出的框，沒變就不重送
        self.timer = self.create_timer(period, self.loop)

        # 統計
        self.fps = 0.0
        self.last_infer_t = time.time()
        self.last_log_t = 0.0
        self.last_result = {}

        self.get_logger().info(
            f'[sp_yolo] 訂閱 {self.image_topic} → 發布 {self.output_topic} '
            f'| {self.img_w}x{self.img_h}, imgsz={self.imgsz}, conf={self.conf}'
        )
        if self.aspect_check:
            self.get_logger().info(
                f'[sp_yolo] 長寬比檢查開啟：寬/高 需在 {self.aspect_min} ~ {self.aspect_max}'
            )
        else:
            self.get_logger().info('[sp_yolo] 長寬比檢查關閉')

    # ------------------------------------------------------------
    # 影像 callback：只存最新一幀，推論交給 timer，避免佇列堆積
    # ------------------------------------------------------------
    def image_callback(self, msg: Image):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest_stamp = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))
        except Exception as e:
            self.get_logger().warn(f'[sp_yolo] cv_bridge 轉換失敗：{e}')

    # ------------------------------------------------------------
    # 推論主迴圈
    # ------------------------------------------------------------
    def loop(self):
        if self.latest_frame is None:
            now = time.time()
            if now - self.last_log_t > 2.0:
                self.get_logger().warn(f'[sp_yolo] 等待影像 {self.image_topic} ...')
                self.last_log_t = now
            return

        if self.latest_stamp == self.last_done_stamp:
            return  # 沒有新影像
        stamp = self.latest_stamp
        self.last_done_stamp = stamp

        frame = cv2.resize(self.latest_frame, (self.img_w, self.img_h),
                           interpolation=cv2.INTER_LINEAR)

        results = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, verbose=False)

        # 先做長寬比檢查丟掉不像球的框，再從剩下的框挑「面積最大」的一顆（通常是最近的球）
        # 順序很重要：先丟再挑，假的大框（布條）才不會搶走真的球
        best = None
        num = 0
        rejected_boxes = []   # 被長寬比檢查丟掉的框：[x, y, w, h, ratio]
        if results and results[0].boxes is not None:
            for box in results[0].boxes:
                conf = float(box.conf[0])
                if conf < self.conf:
                    continue
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                x1 = int(max(0, min(self.img_w - 1, x1)))
                y1 = int(max(0, min(self.img_h - 1, y1)))
                x2 = int(max(0, min(self.img_w - 1, x2)))
                y2 = int(max(0, min(self.img_h - 1, y2)))
                w, h = max(0, x2 - x1), max(0, y2 - y1)
                area = w * h
                if area <= 0:
                    continue

                # 長寬比檢查：球不管遠近都接近正方形，寬/高 ≈ 1
                ratio = w / h
                if self.aspect_check and not (self.aspect_min <= ratio <= self.aspect_max):
                    rejected_boxes.append([x1, y1, w, h, round(ratio, 2)])
                    continue

                num += 1
                if best is None or area > best['area']:
                    best = {
                        'bbox': [x1, y1, w, h],
                        'centroid': [int(x1 + w / 2), int(y1 + h / 2)],
                        'area': int(area),
                        'ratio': round(ratio, 2),
                        'conf': round(conf, 3),
                    }
        rejected = len(rejected_boxes)

        now = time.time()
        dt = now - self.last_infer_t
        self.last_infer_t = now
        if dt > 0:
            inst = 1.0 / dt
            self.fps = inst if self.fps == 0.0 else 0.8 * self.fps + 0.2 * inst

        out = {
            'stamp': {'sec': stamp[0], 'nanosec': stamp[1]},
            'found': best is not None,
            'bbox': best['bbox'] if best else [0, 0, 0, 0],
            'centroid': best['centroid'] if best else [0, 0],
            'area': best['area'] if best else 0,
            'ratio': best['ratio'] if best else 0.0,
            'conf': best['conf'] if best else 0.0,
            'num': num,
            'rejected': rejected,
            'fps': round(self.fps, 1),
            'width': self.img_w,
            'height': self.img_h,
        }
        self.pub.publish(String(data=json.dumps(out, separators=(',', ':'))))
        self.last_result = out

        # 每秒印一次，不洗版
        if now - self.last_log_t > 1.0:
            self.last_log_t = now
            if out['found']:
                self.get_logger().info(
                    f"[sp_yolo] fps={out['fps']:.1f} FOUND area={out['area']} "
                    f"ratio={out['ratio']:.2f} conf={out['conf']:.2f} "
                    f"center={out['centroid']} num={num} rejected={rejected}"
                )
            else:
                self.get_logger().info(
                    f"[sp_yolo] fps={out['fps']:.1f} NONE num={num} rejected={rejected}"
                )
            # 被丟掉的框印出位置與寬高：貼邊 → 頭沒追上；在中間又扁長 → 誤判
            for x, y, w, h, r in rejected_boxes:
                self.get_logger().info(
                    f"[sp_yolo]   rejected bbox=[x={x}, y={y}, w={w}, h={h}] ratio={r:.2f}"
                )

        if self.draw_web:
            self.draw_on_web(best, rejected_boxes)

        if self.show_image:
            vis = frame.copy()
            # 紅框：被長寬比檢查丟掉的框
            for x, y, w, h, r in rejected_boxes:
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 0, 255), 1)
                cv2.putText(vis, f"X r={r:.2f}", (x, max(10, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
            # 綠框：最後選中、發布出去的球
            if best:
                x, y, w, h = best['bbox']
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(vis, f"{best['conf']:.2f} A={best['area']} r={best['ratio']:.2f}",
                            (x, max(10, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            cv2.imshow('sp_yolo', vis)
            cv2.waitKey(1)

    # ------------------------------------------------------------
    # 網頁 Image 畫面畫框
    # image.py 以 cnt 當編號保存圖形，同一個 cnt 再送一次就是「移動」那個框，
    # 不送就一直留在原地，所以沒看到球時要把框移到畫面外（等於隱藏）。
    # cnt 用 DRAW_CNT_BALL 起跳，避開 sp.py 色模用的 1、2。
    # ------------------------------------------------------------
    def _send_box(self, cnt, box, rgb, thickness):
        if box is None:
            box = HIDDEN_BOX
        key = (box, rgb, thickness)
        if self.last_draw.get(cnt) == key:
            return
        self.last_draw[cnt] = key
        xmin, xmax, ymin, ymax = box
        m = DrawImage()
        m.cnt, m.mode = int(cnt), 2   # mode 2 = 矩形
        m.xmin, m.xmax, m.ymin, m.ymax = int(xmin), int(xmax), int(ymin), int(ymax)
        m.rvalue, m.gvalue, m.bvalue = rgb
        m.thickness = int(thickness)
        self.draw_pub.publish(m)

    def draw_on_web(self, best, rejected_boxes):
        if best:
            x, y, w, h = best['bbox']
            self._send_box(DRAW_CNT_BALL, (x, x + w, y, y + h), (0, 255, 0), 2)
        else:
            self._send_box(DRAW_CNT_BALL, None, (0, 255, 0), 2)
        for i in range(MAX_REJECT_DRAW):
            if i < len(rejected_boxes):
                x, y, w, h, _ = rejected_boxes[i]
                self._send_box(DRAW_CNT_BALL + 1 + i, (x, x + w, y, y + h), (255, 0, 0), 1)
            else:
                self._send_box(DRAW_CNT_BALL + 1 + i, None, (255, 0, 0), 1)

    def destroy_node(self):
        # 關掉節點時把框藏起來，避免畫面上留著最後一個框
        if self.draw_web:
            try:
                self.last_draw.clear()
                self.draw_on_web(None, [])
            except Exception:
                pass
        if self.show_image:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SpYoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
