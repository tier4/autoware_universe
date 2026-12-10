cmake_minimum_required(VERSION 3.14)
project(autoware_qcnet)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- find dependencies ---
find_package(autoware_cmake REQUIRED)
autoware_package()

# --- find CUDA/TensorRT dependencies ---
find_package(CUDA)
find_package(CUDAToolkit)
find_package(TENSORRT)

# --- check CUDA tools and TensorRT version ---
if(CUDAToolkit_FOUND AND TENSORRT_FOUND)
  set(CUDA_AVAILABLE TRUE)
  if(TENSORRT_VERSION VERSION_LESS 8.5)
    set(TENSORRT_AVAILABLE FALSE)
    message(WARNING
      "Unsupported version TensorRT ${TENSORRT_VERSION} detected. "
      "This package requires TensorRT 8.5 or later.")
  else()
    set(TENSORRT_AVAILABLE TRUE)
  endif()
else()
  set(CUDA_AVAILABLE FALSE)
  set(TENSORRT_AVAILABLE FALSE)
  message(WARNING "CUDA and TensorRT libraries are not found.")
endif()

# --- link targets ---
# The TensorRT wrapper and the node need CUDA/TensorRT;
# everything else is plain C++ and builds (and is tested) without a GPU toolchain.
file(GLOB_RECURSE QCNET_SOURCES CONFIGURE_DEPENDS src/*.cpp)
if(NOT (CUDA_AVAILABLE AND TENSORRT_AVAILABLE))
  list(FILTER QCNET_SOURCES EXCLUDE REGEX "src/snapshot/qcnet_trt.cpp")
  list(FILTER QCNET_SOURCES EXCLUDE REGEX "src/stream/qcnet_trt.cpp")
  list(FILTER QCNET_SOURCES EXCLUDE REGEX "src/qcnet_node.cpp")
endif()

ament_auto_add_library(${PROJECT_NAME} SHARED ${QCNET_SOURCES})

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

if(CUDA_AVAILABLE AND TENSORRT_AVAILABLE)
  target_include_directories(
    ${PROJECT_NAME}
    PUBLIC
      ${TENSORRT_INCLUDE_DIRS}
      ${CMAKE_CUDA_TOOLKIT_INCLUDE_DIRECTORIES})
  rclcpp_components_register_node(
    ${PROJECT_NAME} PLUGIN "autoware::qcnet::QCNetNode" EXECUTABLE
    ${PROJECT_NAME}_exe)
endif()

if(BUILD_TESTING)
  file(GLOB QCNET_TEST_SOURCES CONFIGURE_DEPENDS test/test_*.cpp)
  if(QCNET_TEST_SOURCES)
    ament_add_ros_isolated_gtest(test_qcnet ${QCNET_TEST_SOURCES})
    target_link_libraries(test_qcnet ${PROJECT_NAME})
  endif()
endif()

autoware_ament_auto_package(INSTALL_TO_SHARE launch config)
