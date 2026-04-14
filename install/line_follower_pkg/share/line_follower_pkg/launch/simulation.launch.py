import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    # Bu dosya, robotun çalışması için gereken tüm parçaları (Gazebo, Robot, Köprü, Kontrolcü)
    # aynı anda başlatan bir 'orkestra şefi' gibidir.

    # 1. Dosya yollarını tanımlıyoruz (Dosyalar nerede?)
    package_name = 'line_follower_pkg'
    pkg_share = get_package_share_directory(package_name)
    
    # Simülasyon dünyası ve robot modelinin nerede olduğunu söylüyoruz
    world_path = os.path.join(pkg_share, 'worlds', 'line_track.world')
    sdf_path = os.path.join(pkg_share, 'models', 'burger_camera.sdf')
    
    # 2. Gazebo Simülasyonunu başlat (Sanal ortamı oluştur)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': f'-r "{world_path}"'}.items(), # Dünyayı yükle ve hemen başlat (-r)
    )

    # 3. Robotu sanal ortama yerleştir (SDF dosyasından robotu 'doğur')
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'turtlebot3_burger',
            '-file', sdf_path, # Kullanılacak model dosyası
            '-x', '0', # Başlangıç konumu x
            '-y', '0', # Başlangıç konumu y
            '-z', '0.1' # Başlangıç konumu z (biraz havada)
        ],
        output='screen',
    )

    # 4. Köprü (Bridge) Kurulumu: Gazebo ve ROS 2'nin birbiriyle konuşmasını sağlar.
    # Gazebo verilerini (görüntü, hız komutu) ROS formatına çevirir.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist', # Hız mesajları
            '/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image', # Kamera görüntüleri
            '/camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo', # Kamera bilgileri
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', # Zaman senkronizasyonu
            '/imu@sensor_msgs/msg/Imu@gz.msgs.IMU' # IMU verisi (Robotun açısını bilmek için)
        ],
        output='screen'
    )

    # 5. Kendi yazdığımız takip kodunu başlat (line_follower.py)
    line_follower = Node(
        package='line_follower_pkg',
        executable='line_follower',
        output='screen',
        parameters=[{'use_sim_time': True}] # Simülasyon saatini kullan (gerçek saati değil)
    )

    # Tüm bu parçaları fırlatıyoruz!
    return LaunchDescription([
        gazebo,
        spawn_robot,
        bridge,
        line_follower
    ])
