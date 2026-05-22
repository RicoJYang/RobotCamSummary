"""实时查看 D435 RGB 视频流，分辨率 640×480。按 q 退出。"""
import pyrealsense2 as rs
import numpy as np
import cv2

pipeline = rs.pipeline()
config   = rs.config()
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
pipeline.start(config)

print("D435 视频流已启动（640×480）— 按 q 退出")
try:
    while True:
        frames = pipeline.wait_for_frames()
        frame  = frames.get_color_frame()
        if not frame:
            continue
        img = np.asanyarray(frame.get_data())
        cv2.imshow("D435 640x480", img)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    pipeline.stop()
    cv2.destroyAllWindows()
