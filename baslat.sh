#!/bin/bash

# 1. ROS 2 (Robot Operating System) Jazzy ortamını sisteme tanıtıyoruz.
source /opt/ros/jazzy/setup.bash

# 2. Proje çalışma alanı (Workspace) kök dizinine giriyoruz.
cd "/mnt/c/Users/ihsan/OneDrive/Desktop/Yol Takip Robotu"

# 3. Projeyi derliyoruz.
echo "Proje derleniyor..."
colcon build

# 4. Derlediğimiz çalışma alanının ayarlarını yüklüyoruz.
source install/setup.bash

# 5. Robotun model tipini Burger olarak seçiyoruz.
export TURTLEBOT3_MODEL=burger

# 6. Simülasyonu ve robot kontrol yazılımını aynı anda başlatıyoruz.
echo "Simülasyon ve takip düğümü başlatılıyor..."
ros2 launch line_follower_pkg simulation.launch.py

