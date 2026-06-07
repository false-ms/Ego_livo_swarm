sudo chmod 777 /dev/ttyACM0 & sleep 2;
roslaunch mavros px4.launch & sleep 6;
rosrun mavros mavcmd long 511 105 4000 0 0 0 0 0 & sleep 3;
rosrun mavros mavcmd long 511 31 4000 0 0 0 0 0 & sleep 3;
rostopic hz /mavros/imu/data_raw
wait;
