#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import pigpio
import time
import sys

# ==========================================
# CẤU HÌNH CHÂN PHẦN CỨNG
# ==========================================
BUTTON_PIN = 27  # Nút nhấn
BUZZER_PIN = 18  # Còi (Hardware PWM)

pi = pigpio.pi()

if not pi.connected:
    print("[PRE-BOOT ERROR] Không thể kết nối với pigpiod!")
    sys.exit(1)

pi.set_mode(BUTTON_PIN, pigpio.INPUT)
pi.set_pull_up_down(BUTTON_PIN, pigpio.PUD_DOWN)
pi.set_mode(BUZZER_PIN, pigpio.OUTPUT)
pi.write(BUZZER_PIN, 0)

print("\n====================================================")
print("[PRE-BOOT] Pi đã khởi động xong. Phát âm thanh báo hiệu...")

# ---------------------------------------------------------
# ÂM THANH BÁO HIỆU SẴN SÀNG (2 tiếng bíp ngắn: Bíp - Bíp)
# ---------------------------------------------------------
for _ in range(2):
    pi.hardware_PWM(BUZZER_PIN, 500, 5000) # Phát 500Hz, 
    time.sleep(0.1)                          # Kêu 0.1s
    pi.hardware_PWM(BUZZER_PIN, 0, 0)        # Tắt
    time.sleep(0.1)                          # Nghỉ 0.1s

print("[PRE-BOOT] Hãy ấn nút (GPIO 27) để nổ máy hệ thống ROS!")
print("====================================================\n")

while True:
    if pi.read(BUTTON_PIN) == 1: 
        print("[PRE-BOOT] -> Đã nhận lệnh từ tài xế!")
        
        # ÂM THANH XÁC NHẬN LỆNH (1 tiếng bíp dài)
        pi.hardware_PWM(BUZZER_PIN, 500, 5000) 
        time.sleep(0.5) 
        pi.hardware_PWM(BUZZER_PIN, 0, 0) 
        pi.write(BUZZER_PIN, 0)
        break
        
    time.sleep(0.1)

print("[PRE-BOOT] Thoát chế độ chờ, bàn giao cho ROS...")
sys.exit(0)
