#得到当前架构
arch=$(uname -m)
#判断架构  arm32 arm64 x86_64
arch=$(uname -m)
if [ "$arch" == "armv7l" ]; then
    echo "当前架构是 arm32"
    # 执行 arm32 相关操作
    sudo /home/roboter/ws/motor_tools/Unitree_MotorTools_v1.2.4_arm32_Linux/swmotor /dev/ttyUSB0
elif [ "$arch" == "aarch64" ]; then
    echo "当前架构是 arm64"
    # 执行 arm64 相关操作
    sudo /home/roboter/ws/motor_tools/Unitree_MotorTools_v1.2.4_arm64_Linux/swmotor /dev/ttyUSB0
elif [ "$arch" == "x86_64" ]; then
    echo "当前架构是 x86_64"
    # 执行 x86_64 相关操作
    sudo /home/roboter/ws/motor_tools/Unitree_MotorTools_v1.2.4_x86_64_Linux/swmotor /dev/ttyUSB0
else
    echo "无法识别的架构: $arch"
fi

rm -rf build
mkdir build
cd build
cmake ..
make -j4

cd ..
sudo ./build/as 