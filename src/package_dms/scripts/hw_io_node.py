#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
import rospy
import pigpio
import threading
from std_msgs.msg import Bool
from package_dms.msg import DmsStatus
from RPLCD.i2c import CharLCD

class HardwareIONode:
    def __init__(self):
        rospy.init_node('hw_io_node', anonymous=True)
        
        self.buzzer_pin = rospy.get_param('buzzer_pin', 18)
        self.button_pin = rospy.get_param('button_pin', 27)

        self.pi = pigpio.pi()
        if not self.pi.connected:
            rospy.logerr("[HW_IO] LỖI: Không thể kết nối pigpiod!")
            exit()

        self.pi.set_mode(self.button_pin, pigpio.INPUT)
        self.pi.set_pull_up_down(self.button_pin, pigpio.PUD_DOWN)
        
        self.pi.set_mode(self.buzzer_pin, pigpio.OUTPUT)
        self.pi.hardware_PWM(self.buzzer_pin, 500, 0)
        self.is_beeping = False

        try:
            self.lcd = CharLCD(i2c_expander='PCF8574', address=0x27, port=1, cols=16, rows=2, backlight_enabled=True)
            self.lcd.clear()
        except Exception as e:
            self.lcd = None

        self.last_lcd_line1 = ""
        self.last_lcd_line2 = ""
        self.prev_button_state = 0
        self.prev_sys_state = 0 # Biến để theo dõi quá trình đổi trạng thái của Bộ não

        self.btn_pub = rospy.Publisher('/dms/button_pressed', Bool, queue_size=1)
        rospy.Subscriber('/dms/status', DmsStatus, self.status_callback)

    def update_lcd(self, line1, line2):
        if self.lcd and (line1 != self.last_lcd_line1 or line2 != self.last_lcd_line2):
            self.lcd.cursor_pos = (0, 0)
            self.lcd.write_string(line1[:16].ljust(16)) 
            self.lcd.cursor_pos = (1, 0)
            self.lcd.write_string(line2[:16].ljust(16))
            self.last_lcd_line1 = line1
            self.last_lcd_line2 = line2

    def status_callback(self, msg):
        # NẾU PHÁT HIỆN NÃO ĐÃ ĐO XONG (Chuyển từ Calib sang Monitor) -> BÍP 2 TIẾNG!
        if self.prev_sys_state == 1 and msg.sys_state == 2:
            self.trigger_calib_beep(times=2)
            
        self.prev_sys_state = msg.sys_state

        if not self.is_beeping: 
            if msg.alarm_level > 0:
                self.pi.hardware_PWM(self.buzzer_pin, 500, 5000) 
            else:
                self.pi.hardware_PWM(self.buzzer_pin, 500, 0)

        if msg.sys_state == 0:
            self.update_lcd("DMS SYSTEM READY", msg.reason)
        elif msg.sys_state == 1:
            self.update_lcd("CALIBRATING...", msg.reason)
        else: 
            if msg.alarm_level == 0:
                self.update_lcd("Safe", msg.reason)
            elif msg.alarm_level == 1:
                self.update_lcd("WARNING: LEVEL 1", msg.reason)
            elif msg.alarm_level == 2:
                self.update_lcd("DANGER: LEVEL 2", msg.reason)

    def trigger_calib_beep(self, times=1):
        def _beep():
            self.is_beeping = True
            for _ in range(times):
                self.pi.hardware_PWM(self.buzzer_pin, 500, 5000)
                rospy.sleep(0.15)
                self.pi.hardware_PWM(self.buzzer_pin, 500, 0)
                rospy.sleep(0.15)
            self.is_beeping = False
        threading.Thread(target=_beep, daemon=True).start()

    def run(self):
        rate = rospy.Rate(50) 
        press_start_time = 0
        shutdown_triggered = False # Cờ báo hiệu tránh gọi lệnh poweroff liên tục
        
        while not rospy.is_shutdown():
            curr_state = self.pi.read(self.button_pin)
            
            # TRẠNG THÁI 1: Vừa mới nhấn nút xuống (Sườn lên)
            if curr_state == 1 and self.prev_button_state == 0:
                press_start_time = rospy.Time.now().to_sec()
                shutdown_triggered = False
            
            # TRẠNG THÁI 2: Đang giữ lỳ nút
            elif curr_state == 1 and self.prev_button_state == 1:
                if not shutdown_triggered:
                    hold_duration = rospy.Time.now().to_sec() - press_start_time
                    if hold_duration >= 3.0:
                        # Đủ 3 giây -> Xử lý tắt ngay lập tức!
                        shutdown_triggered = True 
                        rospy.logwarn("[HW_IO] NHẬN LỆNH SHUTDOWN!")
                        self.update_lcd("SHUTTING DOWN...", "Please wait...")
                        self.trigger_calib_beep(times=3)
                        os.system("sudo poweroff")
            
            # TRẠNG THÁI 3: Vừa nhả nút ra (Sườn xuống)
            elif curr_state == 0 and self.prev_button_state == 1:
                hold_duration = rospy.Time.now().to_sec() - press_start_time
                # Nếu thời gian giữ ngắn (nhưng > 50ms chống nhiễu) VÀ chưa bị kích hoạt tắt máy
                if 0.05 < hold_duration < 3.0 and not shutdown_triggered:
                    # Chạy Calibrate bình thường
                    self.btn_pub.publish(True)
                    self.trigger_calib_beep(times=1)
                    
            self.prev_button_state = curr_state
            rate.sleep()

        self.pi.hardware_PWM(self.buzzer_pin, 0, 0)
        self.pi.stop()
        if self.lcd: self.lcd.clear()

if __name__ == '__main__':
    try:
        node = HardwareIONode()
        node.run()
    except rospy.ROSInterruptException:
        pass
