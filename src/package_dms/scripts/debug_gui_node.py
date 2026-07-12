#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import time  # Thêm thư viện time để làm hiệu ứng nhấp nháy
from sensor_msgs.msg import CompressedImage
from package_dms.msg import DmsStatus, FaceAnalysis, CalibData

class DebugGUINode:
    def __init__(self):
        rospy.init_node('debug_gui_node', anonymous=True)
        
        self.latest_status = None
        self.latest_face = None
        self.latest_calib = None
        
        rospy.Subscriber('/dms/debug_image/compressed', CompressedImage, self.image_callback, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/dms/status', DmsStatus, self.status_callback, queue_size=1)
        rospy.Subscriber('/dms/face_analysis', FaceAnalysis, self.face_callback, queue_size=1)
        rospy.Subscriber('/dms/calib_data', CalibData, self.calib_callback, queue_size=1)

    def status_callback(self, msg): self.latest_status = msg
    def face_callback(self, msg): self.latest_face = msg
    def calib_callback(self, msg): self.latest_calib = msg

    def image_callback(self, msg):
        np_arr = np.frombuffer(msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        h, w = frame.shape[:2]  # Lấy kích thước chiều rộng, chiều cao của camera

        if self.latest_status is not None:
            st = self.latest_status
            
            # Tính toán định dạng thời gian lái xe
            driving_m, driving_s = divmod(int(st.driving_seconds), 60)
            driving_h, driving_m = divmod(driving_m, 60)
            
            # Lấy trạng thái hệ thống
            sys_state_txt = ["WAITING", "CALIBRATING", "MONITORING", "PAUSED"][st.sys_state]

            # ==========================================
            # 1. VẼ KHỐI THÔNG SỐ TỐI GIẢN (GÓC TRÁI)
            # ==========================================
            overlay = frame.copy()
            # Bóp nhỏ khối đen mờ lại vì giờ đã ít chữ hơn
            cv2.rectangle(overlay, (0, 0), (280, 200), (0, 0, 0), -1)
            frame = cv2.addWeighted(overlay, 0.6, frame, 0.4, 0)

            texts = [                
                f"SYS: {sys_state_txt}",
                f"FPS: {st.fps:.1f}", 
                f"Driving Time: {driving_h:02d}:{driving_m:02d}:{driving_s:02d}",
                f"Eye Closed: {st.eye_close_dur:.1f}s",
                f"Head Dist: {st.head_dist_dur:.1f}s",
                f"Gaze Dev: {st.gaze_dev_dur:.1f}s",
                f"ALARM LEVEL: {st.alarm_level}"
            ]

            y_pos = 25
            for text in texts:
                # Mặc định chữ màu xanh lá mạ
                color = (0, 255, 0) 
                
                # Làm nổi bật các con số báo động nhẹ
                if "SYS" in text and "MONITORING" not in text: 
                    color = (0, 255, 255) # Vàng
                elif ("Eye" in text or "Head" in text or "Gaze" in text) and float(text.split(':')[-1].replace('s','').strip() or 0) > 0: 
                    color = (0, 165, 255) # Cam
                elif "ALARM LEVEL: 1" in text: 
                    color = (0, 165, 255) # Cam
                elif "ALARM LEVEL: 2" in text: 
                    color = (0, 0, 255)   # Đỏ
                
                cv2.putText(frame, text, (10, y_pos), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                y_pos += 25

            # ==========================================
            # 2. VẼ HIỆU ỨNG CẢNH BÁO THỊ GIÁC (LEVEL 1 & 2)
            # ==========================================
            if st.alarm_level == 1:
                # Hiệu ứng: Viền đỏ nhấp nháy liên tục 4 lần / giây
                is_blink = int(time.time() * 4) % 2 == 0
                if is_blink:
                    # Vẽ hình chữ nhật rỗng, bo quanh sát viền màn hình, độ dày 20 pixel
                    cv2.rectangle(frame, (0, 0), (w, h), (0, 0, 255), 20)
            
            elif st.alarm_level == 2:
                # Hiệu ứng 1: Viền đỏ đậm, đóng cứng không nhấp nháy để tạo sự nguy hiểm tuyệt đối
                cv2.rectangle(frame, (0, 0), (w, h), (0, 0, 255), 30)
                
                # Hiệu ứng 2: Bảng banner khổng lồ nằm giữa màn hình
                alert_text = "DANGER! WAKE UP"
                font = cv2.FONT_HERSHEY_DUPLEX
                font_scale = 1.5
                thickness = 3
                
                # Dùng toán học tính toán kích thước chuỗi text để căn giữa tuyệt đối
                text_size = cv2.getTextSize(alert_text, font, font_scale, thickness)[0]
                text_x = (w - text_size[0]) // 2
                text_y = (h + text_size[1]) // 2
                
                # Vẽ khối hộp màu đỏ làm nền cho chữ
                pad = 20
                cv2.rectangle(frame, 
                              (text_x - pad, text_y - text_size[1] - pad), 
                              (text_x + text_size[0] + pad, text_y + pad), 
                              (0, 0, 255), -1)
                
                # In chữ màu trắng lọt lòng vào giữa hộp đỏ
                cv2.putText(frame, alert_text, (text_x, text_y), font, font_scale, (255, 255, 255), thickness)

        cv2.imshow("DMS Monitor", frame)
        cv2.waitKey(1)

    def run(self):
        rospy.spin() 
        cv2.destroyAllWindows()

if __name__ == '__main__':
    try:
        node = DebugGUINode()
        node.run()
    except rospy.ROSInterruptException:
        pass
