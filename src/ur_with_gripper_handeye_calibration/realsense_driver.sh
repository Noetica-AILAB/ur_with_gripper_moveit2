ros2 launch realsense2_camera rs_launch.py \
    depth_module.depth_profile:=1280x720x30 \
    rgb_camera.color_profile:=1280x720x30 \
    pointcloud.enable:=true \
    align_depth.enable:=true \
    enable_infra1:=false \
    enable_infra2:=false \
    enable_gyro:=false \
    enable_accel:=false