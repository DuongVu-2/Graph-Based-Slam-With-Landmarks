cmake_minimum_required(VERSION 3.0.2)
project(slam)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  visualization_msgs
  tf
  pcl_ros
  pcl_conversions
  cmake_modules
)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(g2o REQUIRED)
find_package(GTSAM REQUIRED)
include_directories(${GTSAM_INCLUDE_DIR})
catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs visualization_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)
# 5. Include Directories (Thêm đường dẫn header)
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${G2O_INCLUDE_DIRS}
)

# Link các thư viện PCL
link_directories(${PCL_LIBRARY_DIRS})

# *** QUAN TRỌNG: Định nghĩa preprocessor cho PCL ***
add_definitions(${PCL_DEFINITIONS})
add_executable(ndt_node src/NDTScan.cpp)
add_executable(DetectLandmarks src/DetectLandmarks.cpp)
add_executable(init_landmark src/landmark_init.cpp)
target_link_libraries(init_landmark ${catkin_LIBRARIES} g2o_core g2o_types_slam2d g2o_solver_dense g2o_stuff gtsam)
target_link_libraries(DetectLandmarks ${catkin_LIBRARIES})
target_link_libraries(ndt_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)