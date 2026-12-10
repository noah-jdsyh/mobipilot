#!/bin/bash
# EAORA10 (Jetson Orin NX 16G, JetPack 6.2, Ubuntu 22.04 + ROS2 Humble) 一键部署
# 用法: 在工作区根目录执行  bash deploy/setup_eaora10.sh  (需要 nvidia 的 sudo 密码)
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "== 1/5 udev 串口别名 (/dev/ins_data -> ttyTHS1, /dev/lc29h_gnss -> ttyTHS3) =="
sudo cp "$WS/deploy/99-eaora10.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add
sleep 1
ls -l /dev/ins_data /dev/lc29h_gnss

echo "== 2/5 用户组: nvidia 加入 dialout (访问 ttyUSBx 指令口) =="
sudo usermod -aG dialout nvidia

echo "== 3/5 CAN 免密 (launch 中 sudo ip link set can0 ...) =="
echo 'nvidia ALL=(root) NOPASSWD: /sbin/ip' | sudo tee /etc/sudoers.d/vb300-can >/dev/null
sudo chmod 440 /etc/sudoers.d/vb300-can
# vb300-mode 切换脚本免密重启 vb300 服务
echo 'nvidia ALL=(root) NOPASSWD: /bin/systemctl start vb300.service, /bin/systemctl stop vb300.service, /bin/systemctl restart vb300.service' | sudo tee /etc/sudoers.d/vb300-mode >/dev/null
sudo chmod 440 /etc/sudoers.d/vb300-mode

echo "== 4/5 python-can (离线时从 deploy/wheels 安装) =="
if ! python3 -c "import can" 2>/dev/null; then
  pip3 install python-can 2>/dev/null || \
    pip3 install --no-index --find-links "$WS/deploy/wheels" python-can
fi
python3 -c "import can; print('python-can', can.__version__)"

echo "== 5/6 Autoware 感知链系统依赖 (地面分割/聚类/形状估计) =="
sudo apt-get update -qq
sudo apt-get install -y \
  ros-humble-point-cloud-msg-wrapper ros-humble-tl-expected \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-tf2-eigen ros-humble-tf2-sensor-msgs ros-humble-tf2-geometry-msgs \
  libpcl-dev libopencv-dev libyaml-cpp-dev libgoogle-glog-dev

echo "== 6/7 Livox SDK2 (livox_ros_driver2 依赖) =="
if ldconfig -p | grep -q livox_lidar_sdk; then
  echo "Livox SDK2 已安装, 跳过"
else
  SDK="$WS/third_party/Livox-SDK2"
  [ -d "$SDK" ] || { echo "缺少 $SDK —— 把 Livox-SDK2 源码放到 third_party/ 下再运行"; exit 1; }
  cd "$SDK" && mkdir -p build && cd build
  cmake .. && make -j"$(nproc)" && sudo make install && sudo ldconfig
fi

echo "== 7/7 systemd 自启服务 (4G/RTC 对时 + Livox 看门狗 + vb300 全系统) =="
sudo cp "$WS/deploy/rtc-sync.sh" /usr/local/sbin/rtc-sync
sudo cp "$WS/deploy/rtc-sync.service" "$WS/deploy/rtc-sync.timer" /etc/systemd/system/
sudo chmod +x /usr/local/sbin/rtc-sync
sudo cp "$WS/deploy/livox_watchdog.py" /usr/local/sbin/livox-watchdog.py
sudo cp "$WS/deploy/livox-watchdog.service" /etc/systemd/system/
sudo chmod +x /usr/local/sbin/livox-watchdog.py
sudo cp "$WS/deploy/vb300.service" /etc/systemd/system/
sudo cp "$WS/deploy/vb300-mode" /usr/local/bin/vb300-mode
sudo chmod +x /usr/local/bin/vb300-mode
sudo systemctl daemon-reload
sudo systemctl enable rtc-sync.service rtc-sync.timer livox-watchdog.service
sudo systemctl enable vb300.service
# 防止 SSH 断开时 systemd-logind 的 RemoveIPC=yes 清空 /dev/shm/fastrtps_* 导致整套 ROS 2 通信卡死
sudo loginctl enable-linger "$USER"
echo "已开启 loginctl enable-linger $USER (保护 FastDDS 共享内存不被 SSH 断开清空)"
echo "rtc-sync.service/timer 已 enable: 开机优先用 4G 网络时间校正, 并写入 rtc0/rtc1"
echo "livox-watchdog.service 已 enable: Livox 两路点云超时自动退出自驾并重启驱动"
echo "vb300.service 已 enable (未 start; 首次实车验证通过前请勿 start)"
echo "定位模式切换: vb300-mode rtk|ndt|status (模式存于 /home/nvidia/vb300_mode, 重启保持)"
echo "⚠ 自启后拨杆在默认档且条件满足时车辆会自动循迹, 上车先确认拨杆在遥控档!"

echo ""
echo "✅ 部署完成。编译: cd $WS && colcon build && bash fix_ros2run.sh"
echo "   雷达配置: enP1p1s0 = 192.168.1.123 (MID360_config.json 的 host IP 需与本机一致)"
