#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import math
from std_msgs.msg import Bool
from package_dms.msg import FaceAnalysis, DmsStatus, CalibData

class DecisionNode:
    def __init__(self):
        rospy.init_node('decision_node', anonymous=True)
        
        self.ear_thresh_low = rospy.get_param('ear_threshold_low', 0.16)
        self.ear_thresh_high = rospy.get_param('ear_threshold_high', 0.20)
        self.iris_dist_thresh = rospy.get_param('iris_dist_threshold', 0.035)
        
        self.pitch_dev_thresh = rospy.get_param('pitch_dev_threshold', 20.0)
        self.yaw_dev_thresh = rospy.get_param('yaw_dev_threshold', 25.0)
        self.gaze_dev_thresh = rospy.get_param('gaze_dev_threshold', 0.15) 
        
        self.eye_warn_sec = rospy.get_param('eye_close_warn_sec', 2.0)
        self.eye_danger_sec = rospy.get_param('eye_close_danger_sec', 4.0)
        self.head_warn_sec = rospy.get_param('head_distract_warn_sec', 3.0)
        self.gaze_warn_sec = rospy.get_param('gaze_distract_warn_sec', 3.0)
        self.max_driving_sec = rospy.get_param('max_driving_sec', 600.0)
        self.calib_duration = rospy.get_param('calibration_duration', 3.0)

        self.sys_state = 0 
        self.start_driving_time = None
        self.last_frame_time = rospy.Time.now()
        
        self.is_eye_closed_state = False 
        
        self.calib_start_time = None
        self.calib_pitch_list = []
        self.calib_yaw_list = []
        # Tách danh sách đo calib cho từng mắt
        self.calib_gaze_lh_list, self.calib_gaze_lv_list = [], []
        self.calib_gaze_rh_list, self.calib_gaze_rv_list = [], []
        
        self.baseline = {
            'pitch': 0.0, 'yaw': 0.0, 
            'gaze_lh': 0.5, 'gaze_lv': 0.5, 
            'gaze_rh': 0.5, 'gaze_rv': 0.5
        }

        self.eye_closed_start = None
        self.head_dist_start = None
        self.gaze_dev_start = None

        self.status_pub = rospy.Publisher('/dms/status', DmsStatus, queue_size=1)
        self.calib_pub = rospy.Publisher('/dms/calib_data', CalibData, queue_size=1)
        
        rospy.Subscriber('/dms/face_analysis', FaceAnalysis, self.face_callback)
        rospy.Subscriber('/dms/button_pressed', Bool, self.button_callback)

    def button_callback(self, msg):
        if msg.data:
            self.sys_state = 1 
            self.calib_start_time = rospy.Time.now()
            self.calib_pitch_list.clear()
            self.calib_yaw_list.clear()
            self.calib_gaze_lh_list.clear(); self.calib_gaze_lv_list.clear()
            self.calib_gaze_rh_list.clear(); self.calib_gaze_rv_list.clear()
            
            self.eye_closed_start = None
            self.head_dist_start = None
            self.gaze_dev_start = None
            self.is_eye_closed_state = False 

    def face_callback(self, face_msg):
        current_time = rospy.Time.now()
        delta_t = (current_time - self.last_frame_time).to_sec()
        self.last_frame_time = current_time

        status = DmsStatus()
        status.header.stamp = current_time
        status.sys_state = self.sys_state
        status.fps = 1.0 / delta_t if delta_t > 0 else 0
        
        if self.start_driving_time is not None:
            status.driving_seconds = (current_time - self.start_driving_time).to_sec()

        if self.sys_state == 0:
            status.alarm_level = 0
            status.reason = "PRESS BTN TO RUN"
            self.status_pub.publish(status)
            return

        if self.sys_state == 1:
            calib_elapsed = (current_time - self.calib_start_time).to_sec()
            status.calib_progress = min(calib_elapsed / self.calib_duration, 1.0)
            status.alarm_level = 0
            status.reason = "LOOK STRAIGHT"

            if face_msg.face_detected and face_msg.ear >= self.ear_thresh_high:
                self.calib_pitch_list.append(face_msg.raw_pitch)
                self.calib_yaw_list.append(face_msg.raw_yaw)
                self.calib_gaze_lh_list.append(face_msg.gaze_left_h)
                self.calib_gaze_lv_list.append(face_msg.gaze_left_v)
                self.calib_gaze_rh_list.append(face_msg.gaze_right_h)
                self.calib_gaze_rv_list.append(face_msg.gaze_right_v)

            if calib_elapsed >= self.calib_duration:
                if len(self.calib_pitch_list) > 0:
                    self.baseline['pitch'] = sum(self.calib_pitch_list) / len(self.calib_pitch_list)
                    self.baseline['yaw'] = sum(self.calib_yaw_list) / len(self.calib_yaw_list)
                    self.baseline['gaze_lh'] = sum(self.calib_gaze_lh_list) / len(self.calib_gaze_lh_list)
                    self.baseline['gaze_lv'] = sum(self.calib_gaze_lv_list) / len(self.calib_gaze_lv_list)
                    self.baseline['gaze_rh'] = sum(self.calib_gaze_rh_list) / len(self.calib_gaze_rh_list)
                    self.baseline['gaze_rv'] = sum(self.calib_gaze_rv_list) / len(self.calib_gaze_rv_list)
                
                self.sys_state = 2 
                self.start_driving_time = current_time
                
                calib_msg = CalibData()
                calib_msg.header.stamp = current_time
                calib_msg.is_calibrated = True
                calib_msg.baseline_pitch = self.baseline['pitch']
                calib_msg.baseline_yaw = self.baseline['yaw']
                calib_msg.baseline_gaze_left_h = self.baseline['gaze_lh']
                calib_msg.baseline_gaze_left_v = self.baseline['gaze_lv']
                calib_msg.baseline_gaze_right_h = self.baseline['gaze_rh']
                calib_msg.baseline_gaze_right_v = self.baseline['gaze_rv']
                self.calib_pub.publish(calib_msg)
            
            self.status_pub.publish(status)
            return

        if not face_msg.face_detected:
            status.alarm_level = 1
            status.reason = "NO FACE DETECTED"
            self.status_pub.publish(status)
            return

        alarm_level = 0
        current_reason = ""

        if status.driving_seconds > self.max_driving_sec:
            alarm_level = max(alarm_level, 1)
            current_reason = "DRIVING TOO LONG"

        dyn_pitch_thresh = self.pitch_dev_thresh
        dyn_ear_low = self.ear_thresh_low
        dyn_ear_high = self.ear_thresh_high
        if face_msg.smile_ratio > 0.7:
            dyn_pitch_thresh += 15
            dyn_ear_low -= 0.04
            dyn_ear_high -= 0.04
        # 2. [MỚI] Bù trừ khi Liếc Xuống Dưới (Gaze Down)
        # Lấy độ lệch phương dọc (V) của 2 mắt so với lúc Calib (Nhìn thẳng)
        dev_lv = face_msg.gaze_left_v - self.baseline['gaze_lv']
        dev_rv = face_msg.gaze_right_v - self.baseline['gaze_rv']
        avg_dev_v = (dev_lv + dev_rv) / 2.0
        
        # Gaze_v có giá trị 0 ở mí trên, 1 ở mí dưới. 
        # Nếu avg_dev_v > 0.08 nghĩa là con ngươi đang trượt hẳn xuống dưới
        if avg_dev_v > 0.08:
            # Ép ngưỡng nhắm mắt xuống cực thấp vì mí mắt đang sụp theo nhãn cầu!
            dyn_ear_low -= 0.05  # Ví dụ: Giảm từ 0.16 xuống 0.11
            dyn_ear_high -= 0.05 # Ví dụ: Giảm từ 0.20 xuống 0.15

        # 1. KIỂM TRA MẮT
        if not self.is_eye_closed_state:
            avg_iris = (face_msg.iris_left + face_msg.iris_right) / 2.0
            if face_msg.ear < dyn_ear_low and avg_iris < self.iris_dist_thresh:
                self.is_eye_closed_state = True
        else:
            if face_msg.ear > dyn_ear_high:
                self.is_eye_closed_state = False

        if self.is_eye_closed_state:
            if self.eye_closed_start is None: self.eye_closed_start = current_time
            eye_dur = (current_time - self.eye_closed_start).to_sec()
            status.eye_close_dur = eye_dur
            if eye_dur > self.eye_danger_sec:
                alarm_level = max(alarm_level, 2)
                current_reason = "SLEEPING"
            elif eye_dur > self.eye_warn_sec:
                alarm_level = max(alarm_level, 1)
                if current_reason != "SLEEPING": current_reason = "EYES CLOSED"
        else:
            self.eye_closed_start = None
            status.eye_close_dur = 0.0

        # 2. KIỂM TRA QUAY ĐẦU
        pitch_dev = face_msg.raw_pitch - self.baseline['pitch']
        yaw_dev = face_msg.raw_yaw - self.baseline['yaw']
        is_head_dist = abs(yaw_dev) > self.yaw_dev_thresh or abs(pitch_dev) > dyn_pitch_thresh
        
        if is_head_dist:
            status.pose_status = "DISTRACTED"
            if self.head_dist_start is None: self.head_dist_start = current_time
            head_dur = (current_time - self.head_dist_start).to_sec()
            status.head_dist_dur = head_dur
            if head_dur > self.head_warn_sec:
                alarm_level = max(alarm_level, 1)
                if current_reason not in ["SLEEPING", "EYES CLOSED"]: current_reason = "HEAD TURNED"
        else:
            self.head_dist_start = None
            status.head_dist_dur = 0.0
            status.pose_status = "SAFE"

        # 3. KIỂM TRA HƯỚNG NHÌN (Gaze MAX Chiến thuật)
        if not is_head_dist and not self.is_eye_closed_state:
            # Tính độ lệch Vector mắt trái
            dev_lh = face_msg.gaze_left_h - self.baseline['gaze_lh']
            dev_lv = face_msg.gaze_left_v - self.baseline['gaze_lv']
            delta_left = math.sqrt(dev_lh**2 + dev_lv**2)
            
            # Tính độ lệch Vector mắt phải
            dev_rh = face_msg.gaze_right_h - self.baseline['gaze_rh']
            dev_rv = face_msg.gaze_right_v - self.baseline['gaze_rv']
            delta_right = math.sqrt(dev_rh**2 + dev_rv**2)
            
            # Lấy MAX! Mắt nào di chuyển rõ ràng nhất thì tin thằng đó
            max_delta_gaze = max(delta_left, delta_right)
            is_gaze_dev = max_delta_gaze > self.gaze_dev_thresh
            
            if is_gaze_dev:
                status.gaze_status = "DEVIATED"
                if self.gaze_dev_start is None: self.gaze_dev_start = current_time
                gaze_dur = (current_time - self.gaze_dev_start).to_sec()
                status.gaze_dev_dur = gaze_dur
                if gaze_dur > self.gaze_warn_sec:
                    alarm_level = max(alarm_level, 1)
                    if current_reason not in ["SLEEPING", "EYES CLOSED", "HEAD TURNED"]: current_reason = "GAZE DEVIATED"
            else:
                self.gaze_dev_start = None
                status.gaze_dev_dur = 0.0
                status.gaze_status = "SAFE"
        else:
            self.gaze_dev_start = None
            status.gaze_dev_dur = 0.0
            status.gaze_status = "N/A"

        status.alarm_level = alarm_level
        status.reason = current_reason if alarm_level > 0 else "HAVE A SAFE TRIP"
        self.status_pub.publish(status)

if __name__ == '__main__':
    try:
        node = DecisionNode()
        rospy.spin() 
    except rospy.ROSInterruptException:
        pass
