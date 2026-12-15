cmake_minimum_required(VERSION 3.14)
project(autoware_sparsedrive)

find_package(autoware_cmake REQUIRED)
autoware_package()
find_package(Eigen3 REQUIRED)

add_compile_options(-Wno-deprecated-declarations)

# Writes a bag of SparseDrive predictions for perception_reproducer
install(PROGRAMS scripts/generate_reproducer_bag.py DESTINATION lib/${PROJECT_NAME})

option(CUDA_VERBOSE "Verbose output of CUDA modules" OFF)

# set flags for CUDA availability
option(CUDA_AVAIL "CUDA available" OFF)
find_package(CUDA)
if(CUDA_FOUND)
  find_library(CUBLAS_LIBRARIES cublas HINTS
    ${CUDA_TOOLKIT_ROOT_DIR}/lib64
    ${CUDA_TOOLKIT_ROOT_DIR}/lib
  )
  if(CUDA_VERBOSE)
    message("CUDA is available!")
    message("CUDA Libs: ${CUDA_LIBRARIES}")
    message("CUDA Headers: ${CUDA_INCLUDE_DIRS}")
  endif()
  # Note: cublas_device was depreciated in CUDA version 9.2
  #       https://forums.developer.nvidia.com/t/where-can-i-find-libcublas-device-so-or-libcublas-device-a/67251/4
  #       In LibTorch, CUDA_cublas_device_LIBRARY is used.
  unset(CUDA_cublas_device_LIBRARY CACHE)
  set(CUDA_AVAIL ON)
else()
  message("CUDA NOT FOUND")
  set(CUDA_AVAIL OFF)
endif()

# set flags for TensorRT availability
option(TRT_AVAIL "TensorRT available" OFF)
# try to find the tensorRT modules
find_library(NVINFER nvinfer)
find_library(NVONNXPARSER nvonnxparser)
if(NVINFER AND NVONNXPARSER)
  if(CUDA_VERBOSE)
    message("TensorRT is available!")
    message("NVINFER: ${NVINFER}")
    message("NVONNXPARSER: ${NVONNXPARSER}")
  endif()
  set(TRT_AVAIL ON)
else()
  message("TensorRT is NOT available")
  set(TRT_AVAIL OFF)
endif()

if(TRT_AVAIL AND CUDA_AVAIL)
  include_directories(
    include
    ${CUDA_INCLUDE_DIRS}
  )

  if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CUDA_FLAGS ${CMAKE_CUDA_FLAGS} "-g -G")
  endif()

  # cSpell:ignore expt
  list(APPEND CUDA_NVCC_FLAGS "--expt-relaxed-constexpr -diag-suppress 1675 --extended-lambda")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_75,code=sm_75")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_86,code=sm_86")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_87,code=sm_87")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=sm_89")
  if(CUDA_VERSION VERSION_GREATER_EQUAL "12.8")
    if(CUDA_VERSION VERSION_LESS "13.0")
      list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_101,code=sm_101")
    else()  # CUDA 13.0 renamed SM101 to SM110
      list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_110,code=sm_110")
    endif()
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=sm_120")
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=compute_120")
  else()
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=compute_89")
  endif()

  cuda_add_library(${PROJECT_NAME}_cuda_lib SHARED
    lib/lidar/point_feature_kernel.cu
    lib/lidar/preprocess_kernel.cu
    lib/segmentation3d/postprocess_kernel.cu
  )

  target_include_directories(${PROJECT_NAME}_cuda_lib
    SYSTEM PUBLIC
    ${autoware_cuda_utils_INCLUDE_DIRS}
  )

  # The model, free of ROS: only TensorRT, CUDA and Eigen
  add_library(${PROJECT_NAME}_lib SHARED
    lib/architecture.cpp
    lib/camera/encoder.cpp
    lib/detection3d/head.cpp
    lib/detection3d/instance_tracker.cpp
    lib/detection3d/postprocess.cpp
    lib/detection3d/temporal_instance_memory.cpp
    lib/detection3d/temporal_state.cpp
    lib/lidar/encoder.cpp
    lib/motion/head.cpp
    lib/motion/head_config.cpp
    lib/motion/postprocess.cpp
    lib/motion/state.cpp
    lib/online_map/head.cpp
    lib/online_map/head_config.cpp
    lib/online_map/postprocess.cpp
    lib/segmentation3d/head.cpp
    lib/sparsedrive_trt.cpp
  )

  target_compile_definitions(${PROJECT_NAME}_lib PRIVATE
    TENSORRT_VERSION_MAJOR=${TENSORRT_VERSION_MAJOR}
  )

  target_link_libraries(${PROJECT_NAME}_lib
    ${NVINFER}
    ${NVONNXPARSER}
    ${CUDA_LIBRARIES}
    ${CUBLAS_LIBRARIES}
    ${CUDA_curand_LIBRARY}
    ${PROJECT_NAME}_cuda_lib
    autoware_tensorrt_common::autoware_tensorrt_common
    Eigen3::Eigen
  )

  # To suppress unknown-pragmas error. The root-cause is CUB library in CUDA 11.6.
  # This issue was fixed by https://github.com/NVIDIA/cub/commit/7d608bf1dc14553e2fb219eabeed80b76621b6fe
  # autoware_cuda_utils of autoware_universe is header only and exports no target
  target_include_directories(${PROJECT_NAME}_lib
    SYSTEM PUBLIC
    ${CUDA_INCLUDE_DIRS}
    ${autoware_cuda_utils_INCLUDE_DIRS}
  )

  # ROS adapter of the model: parameters, topics and message conversions
  ament_auto_add_library(${PROJECT_NAME}_ros SHARED
    src/ros/ml_package.cpp
    src/ros/object_conversions.cpp
    src/ros/online_map_markers.cpp
    src/ros/output_cloud_messages.cpp
    src/ros/parameters.cpp
    src/ros/point_cloud_conversions.cpp
    src/ros/rclcpp_logger.cpp
    src/ros/topics.cpp
  )

  target_link_libraries(${PROJECT_NAME}_ros
    ${PROJECT_NAME}_lib
  )

  ament_auto_add_library(${PROJECT_NAME}_component SHARED
    src/ros/sparsedrive_node.cpp
  )

  target_link_libraries(${PROJECT_NAME}_component
    ${PROJECT_NAME}_ros
  )

  rclcpp_components_register_node(${PROJECT_NAME}_component
    PLUGIN "autoware::sparsedrive::SparseDriveNode"
    EXECUTABLE ${PROJECT_NAME}_node
  )

  install(
    TARGETS ${PROJECT_NAME}_cuda_lib ${PROJECT_NAME}_lib
    DESTINATION lib
  )

  if(BUILD_TESTING)
    # Tests of the CUDA kernels
    foreach(test_name point_feature_kernel_test preprocess_kernel_test postprocess_kernel_test
        serialized_pooling_metadata_test)
      ament_add_gtest(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name}
        CUDA::cudart
        ${PROJECT_NAME}_cuda_lib
      )
      target_include_directories(${test_name} PRIVATE
        include
        ${CUDA_INCLUDE_DIRS}
      )
      ament_target_dependencies(${test_name} autoware_point_types)
    endforeach()

    # Tests of the library
    foreach(test_name architecture_test config_test camera_encoder_test
        detection3d_postprocess_test instance_tracker_test temporal_state_test
        motion_postprocess_test motion_state_test online_map_test)
      ament_add_gtest(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name}
        CUDA::cudart
        ${PROJECT_NAME}_lib
      )
    endforeach()

    # Tests that need a ROS context
    foreach(test_name object_conversions_test parameters_test topics_test)
      ament_add_ros_isolated_gtest(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name}
        ${PROJECT_NAME}_ros
      )
    endforeach()
  endif()

  autoware_ament_auto_package(
    INSTALL_TO_SHARE
      launch
      config
  )

else()
  autoware_ament_auto_package(
    INSTALL_TO_SHARE
      launch
  )
endif()
