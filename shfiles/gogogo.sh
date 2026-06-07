WS_PATH=$(pwd)

gnome-terminal --window --title="1_Livox_雷达" -- bash -c "source ${WS_PATH}/devel/setup.bash; roslaunch livox_ros_driver2 msg_MID360.launch; exec bash" &
sleep 3  

gnome-terminal --window --title="2_Fast_LIO_建图" -- bash -c "source ${WS_PATH}/devel/setup.bash; roslaunch fast_livo mapping_avia.launch; exec bash" &
sleep 2  

gnome-terminal --window --title="3_mavros" -- bash -c "source ${WS_PATH}/devel/setup.bash; sh ${WS_PATH}/shfiles/change_imu.sh; exec bash" &
sleep 10  


gnome-terminal --window --title="4_PX4Ctrl_控制器" -- bash -c "source ${WS_PATH}/devel/setup.bash; roslaunch px4ctrl run_ctrl.launch; exec bash" &
sleep 5
  
gnome-terminal --window --title="5_规划器" -- bash -c "source ${WS_PATH}/devel/setup.bash; roslaunch ego_planner single_run_in_lidar.launch; exec bash" &
