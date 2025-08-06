cmake_minimum_required(VERSION 3.0.2)
project(perception)

find_package(catkin REQUIRED COMPONENTS
        geometry_msgs
        rospy
        roscpp
        tf2_ros
        sensor_msgs
        cv_bridge
        message_filters
        msgs
        message_runtime
)

catkin_python_setup()

catkin_package(
        CATKIN_DEPENDS geometry_msgs rospy tf2_ros msgs message_runtime
)


include_directories(
        ${catkin_INCLUDE_DIRS}
)


install(PROGRAMS scripts/sensor_tf_broadcaster.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/traffic_light_detector.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})


