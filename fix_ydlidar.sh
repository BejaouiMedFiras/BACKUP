#!/bin/bash

set -e  # exit on error

echo "=== Full fix for YDLiDAR X4 LiDAR on ROS 2 Jazzy ==="

# 1. Backup original source file
cd /root/ros2_ws/src/ydlidar_ros2_driver/src
cp ydlidar_ros2_driver_node.cpp ydlidar_ros2_driver_node.cpp.bak_final
echo "Backup created: ydlidar_ros2_driver_node.cpp.bak_final"

# 2. Replace the entire parameter block with corrected ordering
#    (device_type and lidar_type set BEFORE serial port)
sed -i '/std::string str_optvalue = "\/dev\/ydlidar";/,/bool ret = laser.initialize();/c\
  // Set device identification FIRST (important for serial mode)\
  int optval = TYPE_TRIANGLE;\
  node->declare_parameter<int>("lidar_type", 1);\
  node->get_parameter("lidar_type", optval);\
  laser.setlidaropt(LidarPropLidarType, &optval, sizeof(int));\
\
  optval = YDLIDAR_TYPE_SERIAL;\
  node->declare_parameter<int>("device_type", 1);\
  node->get_parameter("device_type", optval);\
  laser.setlidaropt(LidarPropDeviceType, &optval, sizeof(int));\
\
  // NOW set serial port and other parameters\
  std::string str_optvalue = "/dev/ydlidar";\
  node->declare_parameter<std::string>("port", "");\
  node->get_parameter("port", str_optvalue);\
  laser.setlidaropt(LidarPropSerialPort, str_optvalue.c_str(), str_optvalue.size());\
\
  /// ignore array (expects string)\
  str_optvalue = "";\
  node->declare_parameter<std::string>("ignore_array", "false");\
  node->get_parameter("ignore_array", str_optvalue);\
  laser.setlidaropt(LidarPropIgnoreArray, str_optvalue.c_str(), str_optvalue.size());\
\
  std::string frame_id = "laser_frame";\
  node->declare_parameter<std::string>("frame_id", "laser_frame");\
  node->get_parameter("frame_id", frame_id);\
\
  //////////////////////int property/////////////////\
  optval = 230400;\
  node->declare_parameter<int>("baudrate", 115200);\
  node->get_parameter("baudrate", optval);\
  laser.setlidaropt(LidarPropSerialBaudrate, &optval, sizeof(int));\
\
  optval = 9;\
  node->declare_parameter<int>("sample_rate", 4);\
  node->get_parameter("sample_rate", optval);\
  laser.setlidaropt(LidarPropSampleRate, &optval, sizeof(int));\
\
  optval = 4;\
  node->declare_parameter<int>("abnormal_check_count", 0);\
  node->get_parameter("abnormal_check_count", optval);\
  laser.setlidaropt(LidarPropAbnormalCheckCount, &optval, sizeof(int));\
\
  optval = 0;\
  node->declare_parameter<int>("intensity_bit", 2);\
  node->get_parameter("intensity_bit", optval);\
  laser.setlidaropt(LidarPropIntenstiyBit, &optval, sizeof(int));\
\
  //////////////////////bool property/////////////////\
  bool b_optvalue = false;\
  node->declare_parameter<bool>("fixed_resolution", false);\
  node->get_parameter("fixed_resolution", b_optvalue);\
  laser.setlidaropt(LidarPropFixedResolution, &b_optvalue, sizeof(bool));\
\
  b_optvalue = true;\
  node->declare_parameter<bool>("reversion", false);\
  node->get_parameter("reversion", b_optvalue);\
  laser.setlidaropt(LidarPropReversion, &b_optvalue, sizeof(bool));\
\
  b_optvalue = true;\
  node->declare_parameter<bool>("inverted", false);\
  node->get_parameter("inverted", b_optvalue);\
  laser.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));\
\
  b_optvalue = true;\
  node->declare_parameter<bool>("auto_reconnect", true);\
  node->get_parameter("auto_reconnect", b_optvalue);\
  laser.setlidaropt(LidarPropAutoReconnect, &b_optvalue, sizeof(bool));\
\
  b_optvalue = false;\
  node->declare_parameter<bool>("isSingleChannel", false);\
  node->get_parameter("isSingleChannel", b_optvalue);\
  laser.setlidaropt(LidarPropSingleChannel, &b_optvalue, sizeof(bool));\
\
  b_optvalue = false;\
  node->declare_parameter<bool>("intensity", false);\
  node->get_parameter("intensity", b_optvalue);\
  laser.setlidaropt(LidarPropIntenstiy, &b_optvalue, sizeof(bool));\
\
  b_optvalue = false;\
  node->declare_parameter<bool>("support_motor_dtr", false);\
  node->get_parameter("support_motor_dtr", b_optvalue);\
  laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &b_optvalue, sizeof(bool));\
\
  b_optvalue = false;\
  node->declare_parameter<bool>("debug", false);\
  node->get_parameter("debug", b_optvalue);\
  laser.setEnableDebug(b_optvalue);\
\
  //////////////////////float property/////////////////\
  float f_optvalue = 180.0f;\
  node->declare_parameter<float>("angle_max", 180.0f);\
  node->get_parameter("angle_max", f_optvalue);\
  laser.setlidaropt(LidarPropMaxAngle, &f_optvalue, sizeof(float));\
\
  f_optvalue = -180.0f;\
  node->declare_parameter<float>("angle_min", -180.0f);\
  node->get_parameter("angle_min", f_optvalue);\
  laser.setlidaropt(LidarPropMinAngle, &f_optvalue, sizeof(float));\
\
  f_optvalue = 64.0f;\
  node->declare_parameter<float>("range_max", 12.0f);\
  node->get_parameter("range_max", f_optvalue);\
  laser.setlidaropt(LidarPropMaxRange, &f_optvalue, sizeof(float));\
\
  f_optvalue = 0.1f;\
  node->declare_parameter<float>("range_min", 0.08f);\
  node->get_parameter("range_min", f_optvalue);\
  laser.setlidaropt(LidarPropMinRange, &f_optvalue, sizeof(float));\
\
  f_optvalue = 10.0f;\
  node->declare_parameter<float>("frequency", 10.0f);\
  node->get_parameter("frequency", f_optvalue);\
  laser.setlidaropt(LidarPropScanFrequency, &f_optvalue, sizeof(float));\
\
  bool invalid_range_is_inf = false;\
  node->declare_parameter<bool>("invalid_range_is_inf", true);\
  node->get_parameter("invalid_range_is_inf", invalid_range_is_inf);\
\
  int i_v = 0;\
  node->declare_parameter<int>("m1_mode", 0);\
  node->get_parameter("m1_mode", i_v);\
  laser.setWorkMode(i_v, 0x01);\
  i_v = 0;\
  node->declare_parameter<int>("m2_mode", 0);\
  node->get_parameter("m2_mode", i_v);\
  laser.setWorkMode(i_v, 0x02);\
  i_v = 1;\
  node->declare_parameter<int>("m3_mode", 1);\
  node->get_parameter("m3_mode", i_v);\
  laser.setWorkMode(i_v, 0x04);\
\
  // initialization\
  bool ret = laser.initialize();' ydlidar_ros2_driver_node.cpp

echo "Source code patched with correct parameter order."

# 3. Rebuild the package
cd /root/ros2_ws
colcon build --packages-select ydlidar_ros2_driver
source install/setup.bash
echo "Rebuild successful."

# 4. Create the correct YAML parameter file
cat > /root/ros2_ws/src/ydlidar_ros2_driver/params/X4.yaml << 'EOF'
/**:
  ros__parameters:
    port: "/dev/ttyUSB1"
    frame_id: "laser_frame"
    ignore_array: "false"
    baudrate: 128000
    lidar_type: 1
    device_type: 1
    sample_rate: 4
    abnormal_check_count: 4
    fixed_resolution: false
    intensity_bit: 2
    reversion: false
    inverted: false
    auto_reconnect: true
    isSingleChannel: false
    intensity: false
    support_motor_dtr: true
    debug: false
    angle_max: 180.0
    angle_min: -180.0
    range_max: 12.0
    range_min: 0.08
    frequency: 10.0
    invalid_range_is_inf: false
    m1_mode: 0
    m2_mode: 0
    m3_mode: 1
EOF
echo "YAML file created."

# 5. Check device port
if [ ! -e /dev/ttyUSB1 ]; then
    echo "WARNING: /dev/ttyUSB1 not found."
    echo "Available ports:"
    ls /dev/ttyUSB* 2>/dev/null || echo "None found."
    echo "Please update the 'port' parameter in X4.yaml accordingly."
    read -p "Press Enter to continue anyway..."
fi

# 6. Run the node
echo ""
echo "=== Starting YDLiDAR X4 driver (press Ctrl+C to stop) ==="
ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args --params-file /root/ros2_ws/src/ydlidar_ros2_driver/params/X4.yaml
