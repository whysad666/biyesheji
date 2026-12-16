cmake_minimum_required(VERSION 3.0.2)
project(kfnav_gi)

set(CMAKE_CXX_STANDARD 17)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  std_msgs
  tf
)

find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES kfnav_gi
  CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs std_msgs tf
)

file(GLOB file_src "./src/*.cpp" "./src/*.cc")
add_executable(${PROJECT_NAME}_node ${file_src})
target_link_libraries(${PROJECT_NAME}_node ${catkin_LIBRARIES})
target_link_libraries(${PROJECT_NAME}_node ${YAML_CPP_LIBRARIES})

include_directories(${catkin_INCLUDE_DIRS})
include_directories(${YAML_CPP_INCLUDE_DIRS})
include_directories(/usr/include/eigen3)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/kfnav_gi/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../public)

# Optional fixed-lag factor-graph smoother linked against the source-built GTSAM.
set(GTSAM_BUILD_DIR "/home/whysad/gtsam2.0/gtsam-build" CACHE PATH "GTSAM build tree")
set(GTSAM_SRC_DIR "/home/whysad/gtsam2.0/gtsam-develop" CACHE PATH "GTSAM source tree")
find_library(GTSAM_LIBRARY NAMES gtsam
  PATHS "${GTSAM_BUILD_DIR}/gtsam" "${GTSAM_BUILD_DIR}/lib" NO_DEFAULT_PATH)
if(GTSAM_LIBRARY)
  add_executable(uwb_smoother_node
    src/uwb_smoother/uwb_smoother_node.cpp)
  target_include_directories(uwb_smoother_node PRIVATE
    ${catkin_INCLUDE_DIRS}
    ${GTSAM_SRC_DIR}
    ${GTSAM_BUILD_DIR}
    ${GTSAM_BUILD_DIR}/include
    /usr/include/eigen3)
  target_link_libraries(uwb_smoother_node
    ${catkin_LIBRARIES} ${GTSAM_LIBRARY})
  set_target_properties(uwb_smoother_node PROPERTIES
    BUILD_RPATH "${GTSAM_BUILD_DIR}/gtsam;${GTSAM_BUILD_DIR}/lib;${GTSAM_BUILD_DIR}/gtsam/3rdparty/metis/libmetis;${GTSAM_BUILD_DIR}/gtsam/3rdparty/cephes"
    INSTALL_RPATH "${GTSAM_BUILD_DIR}/gtsam;${GTSAM_BUILD_DIR}/lib;${GTSAM_BUILD_DIR}/gtsam/3rdparty/metis/libmetis;${GTSAM_BUILD_DIR}/gtsam/3rdparty/cephes")
  install(TARGETS uwb_smoother_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
else()
  message(WARNING "libgtsam not found under ${GTSAM_BUILD_DIR}; uwb_smoother_node disabled")
endif()

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
