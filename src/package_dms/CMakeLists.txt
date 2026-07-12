cmake_minimum_required(VERSION 3.0.2)
project(package_dms)

# 1. TÌM KIẾM CÁC CÔNG CỤ CỐT LÕI CỦA ROS
# Nếu thiếu 1 trong các gói này, trình biên dịch sẽ báo lỗi đỏ lòm và dừng lại ngay.
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  cv_bridge
  message_generation
)

# 2. CHỈ ĐỊNH CÁC FILE ĐỊNH DẠNG TIN NHẮN (MESSAGE)
# Khai báo 3 file .msg anh em mình vừa viết để ROS chuẩn bị đem đi "nướng".
add_message_files(
  FILES
  FaceAnalysis.msg
  DmsStatus.msg
  CalibData.msg
)

# 3. KÍCH HOẠT LÒ NƯỚNG MESSAGE
# Lệnh này bắt đầu dịch 3 file .msg trên thành code Python. 
# "DEPENDENCIES std_msgs" nghĩa là trong file msg của mình có xài biến Header của chuẩn ROS.
generate_messages(
  DEPENDENCIES
  std_msgs
)

# 4. CÔNG BỐ KẾT QUẢ CHO CÁC PACKAGE KHÁC
# Giúp các dự án khác (nếu có) hiểu được package dms_system của anh.
catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs cv_bridge message_runtime
)

# 5. CẤP QUYỀN CHẠY CHO FILE PYTHON
# Nếu không có dòng này, lệnh "rosrun" sẽ báo lỗi "không tìm thấy file executable".
catkin_install_python(PROGRAMS
  scripts/vision_core_node.py
  scripts/decision_node.py
  scripts/hw_io_node.py
  scripts/debug_gui_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
