

#!/bin/bash

# 1. Nạp môi trường ROS (Thay thế việc anh phải gõ lệnh source)
source /opt/ros/noetic/setup.bash
source /home/kien/dms_ws/devel/setup.bash

# 2. Vòng lặp chờ Camera (Chưa thấy /dev/video0 thì chưa cho chạy)
echo "[DMS BOOT] Đang kiểm tra Camera..."
while [ ! -e /dev/video0 ]; do
  sleep 1
done
echo "[DMS BOOT] Đã nhận diện Camera!"

# 3. Vòng lặp chờ Arduino (Chờ ttyUSB0 hoặc ttyACM0)
#echo "[DMS BOOT] Đang kiểm tra Arduino..."
#while [ ! -e /dev/ttyUSB0 ] && [ ! -e /dev/ttyACM0 ]; do
#  sleep 1
#done
#echo "[DMS BOOT] Đã nhận diện Arduino!"

# 4. Đợi người dùng nhấn nút rồi mới khởi động hệ thống
echo "[DMS BOOT] Chờ lệnh khởi động từ người dùng..."
python3 /home/kien/dms_ws/wait_start.py

# 5. Kích hoạt ROS với file thực chiến (Tuyệt đối KHÔNG DÙNG file full có GUI)
echo "[DMS BOOT] Phần cứng sẵn sàng. Khởi động ROS..."
roslaunch package_dms dms_deploy.launch
