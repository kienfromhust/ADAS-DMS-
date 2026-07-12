#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import can
from package_dms.msg import DmsStatus

class CANBridgeNode:
    def __init__(self):
        rospy.init_node('can_bridge_node', anonymous=True)
        
        # 1. Khởi tạo kết nối trực tiếp với card mạng CAN phần cứng
        try:
            self.bus = can.interface.Bus(channel='can0', interface='socketcan')
            rospy.loginfo("[CAN BRIDGE] Đã kết nối thành công với can0! Sẵn sàng truyền lệnh.")
        except OSError as e:
            rospy.logerr(f"[CAN BRIDGE] Lỗi kết nối SocketCAN: {e}. Vui lòng chạy lệnh sudo ip link set can0 up...")
            rospy.signal_shutdown("CAN Interface down")
            return

        self.last_alarm_level = -1 
        
        # ID định danh của Node DMS trên mạng CAN (ID: 16 trong hệ thập phân, 0x10 hệ Hex)
        self.can_id = 0x010 
        
        # Vẫn tiếp tục nghe từ Bộ Não (Decision Node)
        rospy.Subscriber('/dms/status', DmsStatus, self.status_callback)

        # Đảm bảo đóng kết nối mạng khi Node bị tắt
        rospy.on_shutdown(self.shutdown_hook)

    def status_callback(self, msg):
        # TỐI ƯU HÓA: Chỉ bắn CAN Frame khi cấp độ nguy hiểm thực sự thay đổi!
        if msg.alarm_level != self.last_alarm_level:
            
            # Đóng gói dữ liệu thành chuẩn CAN Message (11-bit ID)
            # data nhận một mảng (list), ta truyền đúng 1 byte giá trị alarm_level
            can_msg = can.Message(
                arbitration_id=self.can_id,
                data=[msg.alarm_level], 
                is_extended_id=False
            )
            
            try:
                self.bus.send(can_msg)
                rospy.loginfo(f"[CAN TX] ID: {hex(self.can_id)} | Payload: [{msg.alarm_level}]")
            except can.CanError as e:
                rospy.logwarn(f"[CAN TX] Lỗi gửi CAN Frame: {e}")
            
            # Cập nhật lại trạng thái
            self.last_alarm_level = msg.alarm_level

    def shutdown_hook(self):
        rospy.loginfo("[CAN BRIDGE] Ngắt kết nối CAN Bus an toàn.")
        if hasattr(self, 'bus'):
            self.bus.shutdown()

if __name__ == '__main__':
    try:
        node = CANBridgeNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
