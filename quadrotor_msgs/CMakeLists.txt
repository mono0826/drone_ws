cmake_minimum_required(VERSION 2.8.3)
project(quadrotor_msgs)

find_package(catkin REQUIRED COMPONENTS
  #armadillo
  roscpp
  nav_msgs
  geometry_msgs
  message_generation
#  cmake_utils
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    # include
    )


add_message_files(
  DIRECTORY msg
  FILES
  PositionCommand.msg
  Px4ctrlDebug.msg
  TakeoffLand.msg
  UAVControlCMD.msg
  UAVInfo.msg
  State.msg
)

generate_messages(
    DEPENDENCIES
    geometry_msgs
    nav_msgs
)

catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES encode_msgs decode_msgs
  CATKIN_DEPENDS geometry_msgs nav_msgs
  #DEPENDS system_lib
  CATKIN_DEPENDS message_runtime
)



