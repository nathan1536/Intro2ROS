cmake_minimum_required(VERSION 3.0.2)
project(decision)


find_package(catkin REQUIRED COMPONENTS
        geometry_msgs
        roscpp
        rospy
        std_msgs
        msgs
)

catkin_package(
        CATKIN_DEPENDS geometry_msgs rospy msgs
)


include_directories(
        ${catkin_INCLUDE_DIRS}
)


catkin_install_python(PROGRAMS
        scripts/decision_making.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)


