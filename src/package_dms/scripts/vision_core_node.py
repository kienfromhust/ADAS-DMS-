#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import mediapipe as mp
import numpy as np
import math
from sensor_msgs.msg import CompressedImage
from package_dms.msg import FaceAnalysis

# ==========================================
# CÁC HÀM TOÁN HỌC & AI
# ==========================================
def euclidean_distance(p1, p2): return math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)

def calculate_ear(landmarks, width, height):
    right_eye_idx = [33, 160, 158, 133, 153, 144]
    pts = [(int(landmarks[i].x * width), int(landmarks[i].y * height)) for i in right_eye_idx]
    v1 = euclidean_distance(pts[1], pts[5])
    v2 = euclidean_distance(pts[2], pts[4])
    h = euclidean_distance(pts[0], pts[3])
    return (v1 + v2) / (2.0 * h) if h > 0 else 0

def get_smile_ratio(landmarks, width, height):
    mouth_l = (landmarks[61].x * width, landmarks[61].y * height)
    mouth_r = (landmarks[291].x * width, landmarks[291].y * height)
    eye_l = (landmarks[33].x * width, landmarks[33].y * height)
    eye_r = (landmarks[263].x * width, landmarks[263].y * height)
    mouth_width = euclidean_distance(mouth_l, mouth_r)
    face_width = euclidean_distance(eye_l, eye_r)
    return mouth_width / face_width if face_width > 0 else 1.0

def get_single_iris_dist(landmarks, width, height, iris_idx, outer_idx, inner_idx, bottom_idx):
    iris_center = (landmarks[iris_idx].x * width, landmarks[iris_idx].y * height)
    eye_bottom = (landmarks[bottom_idx].x * width, landmarks[bottom_idx].y * height)
    eye_inner = (landmarks[inner_idx].x * width, landmarks[inner_idx].y * height)
    eye_outer = (landmarks[outer_idx].x * width, landmarks[outer_idx].y * height)
    eye_width = euclidean_distance(eye_inner, eye_outer)
    iris_to_bottom = euclidean_distance(iris_center, eye_bottom)
    return iris_to_bottom / eye_width if eye_width > 0 else 0

def get_both_iris_dist(landmarks, width, height):
    iris_l = get_single_iris_dist(landmarks, width, height, 468, 33, 133, 145)
    iris_r = get_single_iris_dist(landmarks, width, height, 473, 263, 362, 374)
    return iris_l, iris_r

def get_head_pose(landmarks, width, height):
    face_2d, face_3d = [], []
    for idx, lm in enumerate(landmarks):
        if idx in [1, 152, 226, 446, 57, 287]:
            x, y = int(lm.x * width), int(lm.y * height)
            face_2d.append([x, y])
            if idx == 1:     face_3d.append([0.0, 0.0, 0.0])
            elif idx == 152: face_3d.append([0.0, -330.0, -65.0])
            elif idx == 226: face_3d.append([-225.0, 170.0, -135.0])
            elif idx == 446: face_3d.append([225.0, 170.0, -135.0])
            elif idx == 57:  face_3d.append([-150.0, -150.0, -125.0])
            elif idx == 287: face_3d.append([150.0, -150.0, -125.0])

    face_2d = np.array(face_2d, dtype=np.float64)
    face_3d = np.array(face_3d, dtype=np.float64)
    focal_length = 1 * width
    cam_matrix = np.array([[focal_length, 0, width / 2], [0, focal_length, height / 2], [0, 0, 1]])
    dist_matrix = np.zeros((4, 1), dtype=np.float64)

    success, rot_vec, trans_vec = cv2.solvePnP(face_3d, face_2d, cam_matrix, dist_matrix)
    rmat, _ = cv2.Rodrigues(rot_vec)
    sy = math.sqrt(rmat[0, 0] * rmat[0, 0] + rmat[1, 0] * rmat[1, 0])
    if not (sy < 1e-6):
        pitch = math.atan2(rmat[2, 1], rmat[2, 2]) * 180 / math.pi
        yaw = math.atan2(-rmat[2, 0], sy) * 180 / math.pi
        roll = math.atan2(rmat[1, 0], rmat[0, 0]) * 180 / math.pi
    else:
        pitch = math.atan2(-rmat[1, 2], rmat[1, 1]) * 180 / math.pi
        yaw = math.atan2(-rmat[2, 0], sy) * 180 / math.pi
        roll = 0

    if pitch > 90:   pitch = 180 - pitch
    elif pitch < -90: pitch = -180 - pitch
    if roll > 90:   roll = 180 - roll
    elif roll < -90: roll = -180 - roll
    return pitch, yaw, roll

# [CẬP NHẬT] Hàm tính Gaze linh hoạt cho từng mắt
def get_single_gaze_ratio(landmarks, width, height, iris_idx, inner_idx, outer_idx, top_idx, bottom_idx):
    iris_center = (landmarks[iris_idx].x * width, landmarks[iris_idx].y * height)
    eye_inner = (landmarks[inner_idx].x * width, landmarks[inner_idx].y * height)
    eye_outer = (landmarks[outer_idx].x * width, landmarks[outer_idx].y * height)
    eye_top = (landmarks[top_idx].x * width, landmarks[top_idx].y * height)
    eye_bottom = (landmarks[bottom_idx].x * width, landmarks[bottom_idx].y * height)

    width_eye = euclidean_distance(eye_outer, eye_inner)
    height_eye = euclidean_distance(eye_top, eye_bottom)
    if width_eye == 0 or height_eye == 0: return 0.5, 0.5
    ratio_h = euclidean_distance(iris_center, eye_inner) / width_eye
    ratio_v = euclidean_distance(iris_center, eye_top) / height_eye
    return ratio_h, ratio_v

class VisionCoreNode:
    def __init__(self):
        rospy.init_node('vision_core_node', anonymous=True)
        self.face_pub = rospy.Publisher('/dms/face_analysis', FaceAnalysis, queue_size=1)
        self.debug_img_pub = rospy.Publisher('/dms/debug_image/compressed', CompressedImage, queue_size=1)
        
        cam_index = rospy.get_param('~camera_index', 0)
        self.cap = cv2.VideoCapture(cam_index)
        
        self.mp_face_mesh = mp.solutions.face_mesh
        self.face_mesh = self.mp_face_mesh.FaceMesh(
            max_num_faces=1, refine_landmarks=True,
            min_detection_confidence=0.5, min_tracking_confidence=0.5
        )
        self.frame_counter = 0

    def run(self):
        rospy.loginfo("[VISION CORE] Đã khởi động Camera và AI MediaPipe.")
        while not rospy.is_shutdown():
            success, frame = self.cap.read()
            if not success:
                continue
            
            self.frame_counter += 1
            frame = cv2.flip(frame, 1)
            h_img, w_img, _ = frame.shape
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results = self.face_mesh.process(rgb_frame)

            msg = FaceAnalysis()
            msg.header.stamp = rospy.Time.now()
            msg.face_detected = False

            if results.multi_face_landmarks:
                landmarks = results.multi_face_landmarks[0].landmark
                
                # =======================================================
                # BỘ LỌC DRIVER ROI (CHỐNG NHIỄU GHẾ PHỤ)
                # =======================================================
                # 1. Tính toán Vị trí Tâm (X) và Kích thước khuôn mặt
                x_coords = [lm.x for lm in landmarks]
                face_center_x = sum(x_coords) / len(x_coords) # Giá trị từ 0.0 (trái) đến 1.0 (phải)
                face_width = max(x_coords) - min(x_coords)
                
                # 2. Điều kiện lọc:
                # - Nếu mặt nằm quá sát mép trái (VD: < 0.35) hoặc quá sát mép phải (VD: > 0.85)
                # - Hoặc khuôn mặt quá nhỏ (VD: width < 0.1) -> Do người ngồi hàng ghế sau
                # => Coi như BẮT NHẦM, đánh giá là KHÔNG THẤY TÀI XẾ!
                
                if face_center_x < 0.3 or face_center_x > 0.7 or face_width < 0.05:
                    msg.face_detected = False
                    # Báo log ra Terminal màu vàng để anh dễ Debug
                    rospy.logwarn_throttle(2.0, f"[VISION] Đã chặn mặt ghế phụ! (Tâm X: {face_center_x:.2f}, Rộng: {face_width:.2f})")
                else:
                    # ĐÂY CHÍNH XÁC LÀ TÀI XẾ
                    msg.face_detected = True
                    
                    msg.ear = calculate_ear(landmarks, w_img, h_img)
                    msg.raw_pitch, msg.raw_yaw, msg.roll = get_head_pose(landmarks, w_img, h_img)
                    msg.smile_ratio = get_smile_ratio(landmarks, w_img, h_img)
                    msg.iris_left, msg.iris_right = get_both_iris_dist(landmarks, w_img, h_img)
                    
                    msg.gaze_left_h, msg.gaze_left_v = get_single_gaze_ratio(landmarks, w_img, h_img, 468, 133, 33, 159, 145)
                    msg.gaze_right_h, msg.gaze_right_v = get_single_gaze_ratio(landmarks, w_img, h_img, 473, 362, 263, 386, 374)
                    
                    # Chỉ vẽ hình khi chắc chắn là tài xế (Tiết kiệm CPU)
                    if self.debug_img_pub.get_num_connections() > 0 and self.frame_counter % 3 == 0:
                        pose_idx = [1, 152, 226, 446, 57, 287]
                        for idx in pose_idx: cv2.circle(frame, (int(landmarks[idx].x * w_img), int(landmarks[idx].y * h_img)), 4, (0, 0, 255), -1)
                        smile_idx = [61, 291]
                        for idx in smile_idx: cv2.circle(frame, (int(landmarks[idx].x * w_img), int(landmarks[idx].y * h_img)), 4, (0, 255, 255), -1)
                        eye_idx = [160, 158, 153, 144, 159, 145] 
                        for idx in eye_idx: cv2.circle(frame, (int(landmarks[idx].x * w_img), int(landmarks[idx].y * h_img)), 2, (255, 0, 0), -1)
                        cv2.circle(frame, (int(landmarks[468].x * w_img), int(landmarks[468].y * h_img)), 4, (0, 255, 0), -1)
                        cv2.circle(frame, (int(landmarks[473].x * w_img), int(landmarks[473].y * h_img)), 4, (0, 255, 0), -1)

            self.face_pub.publish(msg)

            if self.debug_img_pub.get_num_connections() > 0 and self.frame_counter % 3 == 0:
                img_msg = CompressedImage()
                img_msg.header.stamp = rospy.Time.now()
                img_msg.format = "jpeg"
                _, encoded_img = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                img_msg.data = encoded_img.tobytes()
                self.debug_img_pub.publish(img_msg)

        self.cap.release()

if __name__ == '__main__':
    try:
        node = VisionCoreNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
