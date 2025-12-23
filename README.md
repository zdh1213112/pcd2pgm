# pcd2pgm_package（ROS2 humble）
点云pcd文件转二维栅格地图

# 带参数启动（覆盖默认值）
ros2 launch pcd2pgm pcd2pgm.launch.py \
  file_directory:="/home/zhangdh/maps/" \      # PCD文件目录路径
  file_name:=my_map \                        # PCD文件名（不含扩展名）
  map_resolution:=0.1 \                     # 栅格地图分辨率（米/像素）
  thre_z_min:=0.2 \                         # 直通滤波最小高度阈值（米）
  thre_z_max:=2.0                           # 直通滤波最大高度阈值（米）
  
# 正确的launch命令
ros2 launch pcd2pgm pcd2pgm.launch.py \
  file_directory:="/home/zhangdh/fast_lio_ws/Map/" \
  file_name:="global_sparse3" \
  map_resolution:=0.1 \
  thre_z_min:=0.2 \
  thre_z_max:=2.0                     
  
  
#启动后可以在rviz2中查看
ros2 topic lsit中查看发布的/map节点；
rviz2-->add-->topic-->map  
