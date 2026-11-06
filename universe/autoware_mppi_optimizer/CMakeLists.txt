cmake_minimum_required(VERSION 3.14)
project(autoware_mppi_optimizer)

option(MPPI_BUILD_PERFORMANCE_BENCHMARKS "Build the manually invoked MPPI benchmark" OFF)

find_package(autoware_cmake REQUIRED)
autoware_package()

generate_parameter_library(trajectory_mppi_optimizer_parameters
  param/trajectory_mppi_optimizer_parameters.yaml
)

ament_auto_add_library(mppi_trajectory_utils SHARED
  src/first_order_dubins/trajectory_utils.cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_cost_report_parser
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_generate_cost_report.py"
  )
  set_tests_properties(test_cost_report_parser PROPERTIES LABELS "cost;unit" TIMEOUT 30)

  ament_add_gtest(test_path_tracking_geometry
    test/test_path_tracking_geometry.cpp
  )
  target_include_directories(test_path_tracking_geometry PRIVATE include)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # The shared header contains CUDA unroll pragmas; this target uses an ordinary host compiler.
    target_compile_options(test_path_tracking_geometry PRIVATE -Wno-unknown-pragmas)
  endif()
  set_target_properties(test_path_tracking_geometry PROPERTIES CXX_STANDARD 17)
  set_tests_properties(test_path_tracking_geometry PROPERTIES LABELS "cost;unit" TIMEOUT 30)

  ament_add_gtest(test_preferred_lane_centerline test/test_preferred_lane_centerline.cpp)
  target_link_libraries(test_preferred_lane_centerline mppi_trajectory_utils)
  set_target_properties(test_preferred_lane_centerline PROPERTIES CXX_STANDARD 17)
  set_tests_properties(test_preferred_lane_centerline PROPERTIES LABELS "cost;unit" TIMEOUT 30)

  ament_add_gtest(test_mppi_trajectory_utils
    test/test_trajectory_utils.cpp
  )
  target_link_libraries(test_mppi_trajectory_utils
    mppi_trajectory_utils
  )

  ament_add_gtest(test_predicted_objects_obstacles test/test_predicted_objects_obstacles.cpp)
  target_link_libraries(test_predicted_objects_obstacles mppi_trajectory_utils)
  set_target_properties(test_predicted_objects_obstacles PROPERTIES CXX_STANDARD 17)
  set_tests_properties(test_predicted_objects_obstacles PROPERTIES LABELS "cpu;unit" TIMEOUT 30)

  ament_add_gtest(test_mppi_application_status
    test/test_mppi_application_status.cpp
  )
  target_include_directories(test_mppi_application_status PRIVATE include)
  set_target_properties(test_mppi_application_status PROPERTIES CXX_STANDARD 17)

  ament_add_gtest(test_input_collision_activation_hold
    test/test_input_collision_activation_hold.cpp
  )
  target_include_directories(test_input_collision_activation_hold PRIVATE include)
  set_target_properties(test_input_collision_activation_hold PROPERTIES CXX_STANDARD 17)
endif()

# Find CUDA
option(CUDA_AVAIL "CUDA available" OFF)
find_package(CUDA)
if(CUDA_FOUND)
  find_library(CUBLAS_LIBRARIES cublas HINTS
    ${CUDA_TOOLKIT_ROOT_DIR}/lib64
    ${CUDA_TOOLKIT_ROOT_DIR}/lib
  )
  if(CUDA_VERBOSE)
    message(STATUS "CUDA is available!")
    message(STATUS "CUDA Libs: ${CUDA_LIBRARIES}")
    message(STATUS "CUDA Headers: ${CUDA_INCLUDE_DIRS}")
  endif()
  unset(CUDA_cublas_device_LIBRARY CACHE)
  set(CUDA_AVAIL ON)
else()
  message(WARNING "CUDA NOT FOUND")
  set(CUDA_AVAIL OFF)
endif()

if(CUDA_AVAIL)
  set(MPPI_CUDA_ARCH_LIST "Auto" CACHE STRING "CUDA architectures (Auto or e.g. 8.9 for headless Ada builds)")
  find_package(MPPI-Generic REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  pluginlib_export_plugin_description_file(
    autoware_trajectory_modifier trajectory_modifier_plugins.xml)
  add_library(mppi_extensions INTERFACE)
  add_library(MppiExtensions::extensions ALIAS mppi_extensions)
  target_include_directories(mppi_extensions BEFORE INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
  target_link_libraries(mppi_extensions INTERFACE MPPI::MPPI)

  # acados reaches this package transitively, through autoware_trajectory_modifier.
  # libacados.so lists libqpOASES_e.so / libhpipm.so / libblasfeo.so.0 as DT_NEEDED
  # but carries no usable search path for them, and we link the trajectory_modifier
  # libraries directly instead of through ament_target_dependencies -- so the
  # "-L<acados>/lib" that autoware_trajectory_modifier publishes via
  # ament_export_link_flags never reaches our link line. ld then cannot locate those
  # transitive DSOs and every acados symbol comes back undefined.
  # Same workaround as autoware_trajectory_modifier/CMakeLists.txt: resolve the
  # acados lib dir, link its runtime libs directly so they land as DT_NEEDED on our
  # own binaries (surviving pluginlib dlopen without LD_LIBRARY_PATH), and record
  # the directory in the build/install RPATH.
  find_package(acados QUIET)
  set(_mppi_acados_lib_dir "")
  if(TARGET acados)
    get_target_property(_mppi_acados_location acados IMPORTED_LOCATION)
    if(NOT _mppi_acados_location)
      get_target_property(_mppi_acados_location acados IMPORTED_LOCATION_RELEASE)
    endif()
    if(_mppi_acados_location)
      get_filename_component(_mppi_acados_lib_dir "${_mppi_acados_location}" DIRECTORY)
    endif()
  endif()
  if(NOT _mppi_acados_lib_dir AND DEFINED ENV{ACADOS_SOURCE_DIR})
    set(_mppi_acados_lib_dir "$ENV{ACADOS_SOURCE_DIR}/lib")
  endif()
  if(NOT _mppi_acados_lib_dir AND EXISTS "/opt/acados/lib")
    set(_mppi_acados_lib_dir "/opt/acados/lib")
  endif()
  if(NOT _mppi_acados_lib_dir OR NOT EXISTS "${_mppi_acados_lib_dir}")
    set(_mppi_acados_lib_dir "")
    message(WARNING
      "MPPI acados: could not locate the acados lib directory. Linking against "
      "acados' transitive dependencies may fail; set ACADOS_SOURCE_DIR or install "
      "acados under /opt/acados.")
  endif()

  set(_mppi_acados_runtime_libs "")
  if(_mppi_acados_lib_dir)
    foreach(_mppi_acados_dep qpOASES_e hpipm blasfeo)
      find_library(_mppi_acados_dep_path NAMES ${_mppi_acados_dep}
        PATHS "${_mppi_acados_lib_dir}" NO_DEFAULT_PATH)
      if(NOT _mppi_acados_dep_path)
        find_library(_mppi_acados_dep_path NAMES ${_mppi_acados_dep})
      endif()
      if(_mppi_acados_dep_path)
        list(APPEND _mppi_acados_runtime_libs "${_mppi_acados_dep_path}")
      endif()
      unset(_mppi_acados_dep_path CACHE)
    endforeach()
  endif()

  # Attach the resolved acados runtime to one target. -rpath-link lets ld resolve
  # the transitive DSOs while linking; --no-as-needed keeps them as DT_NEEDED even
  # though this package references none of their symbols directly. The as-needed
  # pair is passed through target_link_libraries rather than target_link_options so
  # that it actually brackets the libraries on the generated link line.
  function(mppi_link_acados_runtime target)
    if(NOT _mppi_acados_lib_dir)
      return()
    endif()
    if(UNIX AND NOT APPLE)
      target_link_options(${target} PRIVATE
        "LINKER:-rpath-link,${_mppi_acados_lib_dir}")
    endif()
    if(_mppi_acados_runtime_libs)
      if(UNIX AND NOT APPLE)
        target_link_libraries(${target}
          "-Wl,--no-as-needed" ${_mppi_acados_runtime_libs} "-Wl,--as-needed")
      else()
        target_link_libraries(${target} ${_mppi_acados_runtime_libs})
      endif()
    endif()
    set_property(TARGET ${target} APPEND PROPERTY
      BUILD_RPATH "${_mppi_acados_lib_dir}")
    set_property(TARGET ${target} APPEND PROPERTY
      INSTALL_RPATH "${_mppi_acados_lib_dir}")
  endfunction()

  set(CUDA_PROPAGATE_HOST_FLAGS OFF)
  list(APPEND CUDA_NVCC_FLAGS "--expt-relaxed-constexpr -diag-suppress 20012")
  list(APPEND CUDA_NVCC_FLAGS "--extended-lambda")
  list(APPEND CUDA_NVCC_FLAGS "-Xcompiler=-std=c++17")
  # Parallelize NVCC device-code passes (CUDA 11.5+); 0 = use all host cores.
  list(APPEND CUDA_NVCC_FLAGS "--threads" "0")
  list(APPEND CUDA_NVCC_FLAGS "-lineinfo")
  list(APPEND CUDA_NVCC_FLAGS "--maxrregcount=64")

  # Group bounds require IEEE arithmetic, gradual underflow and correctly rounded sqrt.
  # NVCC does not expose every precision switch as a preprocessor macro. Conservatively
  # disable pruning for nonstandard math flags, including flags injected through the env.
  set(_mppi_projection_math_flags "${CUDA_NVCC_FLAGS};${CMAKE_CXX_FLAGS};$ENV{NVCC_PREPEND_FLAGS};$ENV{NVCC_APPEND_FLAGS}")
  foreach(_mppi_config DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    string(APPEND _mppi_projection_math_flags ";${CUDA_NVCC_FLAGS_${_mppi_config}};${CMAKE_CXX_FLAGS_${_mppi_config}}")
  endforeach()
  string(REPLACE "\"" "" _mppi_projection_math_flags "${_mppi_projection_math_flags}")
  string(REPLACE "'" "" _mppi_projection_math_flags "${_mppi_projection_math_flags}")
  set(_mppi_projection_precise_math 1)
  if(_mppi_projection_math_flags MATCHES "use_fast_math|ftz[= ;]+(true|1)|prec-(sqrt|div)[= ;]+(false|0)|-Ofast|-ffast-math|-funsafe-math|-ffinite-math|-fassociative-math|-freciprocal-math|/fp:fast")
    set(_mppi_projection_precise_math 0)
    message(STATUS "MPPI spatial pruning disabled: nonstandard floating-point flags")
  endif()
  add_definitions(-DMPPI_PROJECTION_PRECISE_MATH=${_mppi_projection_precise_math})

  # CUDA architectures to build device code for.
  #   Default : the portable gencode list shared with the perception/sensing CUDA
  #             packages. Needs no GPU at configure time, so it also works on
  #             headless build machines and in containers started without --gpus.
  #   Auto    : detect the GPU(s) on this machine and build only for those. Much
  #             faster -- MPPI-Generic is template-heavy and every extra SM is a
  #             full device-code pass -- but only valid when the build host has
  #             the target GPU.
  #   <list>  : an explicit capability list, e.g. -DMPPI_CUDA_ARCH=8.6, passed
  #             through to CUDA_SELECT_NVCC_ARCH_FLAGS.
  set(MPPI_CUDA_ARCH "Default" CACHE STRING
    "CUDA architectures for MPPI: Default, Auto, or an explicit list (e.g. 8.6)")

  if(MPPI_CUDA_ARCH STREQUAL "Default")
    set(MPPI_CUDA_ARCH_FLAGS
      "-gencode arch=compute_75,code=sm_75"
      "-gencode arch=compute_86,code=sm_86"
      "-gencode arch=compute_87,code=sm_87"
      "-gencode arch=compute_89,code=sm_89")
    if(CUDA_VERSION VERSION_GREATER_EQUAL "12.8")
      if(CUDA_VERSION VERSION_LESS "13.0")
        list(APPEND MPPI_CUDA_ARCH_FLAGS "-gencode arch=compute_101,code=sm_101")
      else()  # CUDA 13.0 renamed SM101 to SM110
        list(APPEND MPPI_CUDA_ARCH_FLAGS "-gencode arch=compute_110,code=sm_110")
      endif()
      list(APPEND MPPI_CUDA_ARCH_FLAGS "-gencode arch=compute_120,code=sm_120")
      list(APPEND MPPI_CUDA_ARCH_FLAGS "-gencode arch=compute_120,code=compute_120")
    else()
      list(APPEND MPPI_CUDA_ARCH_FLAGS "-gencode arch=compute_89,code=compute_89")
    endif()
  else()
    cuda_select_nvcc_arch_flags(MPPI_CUDA_ARCH_FLAGS ${MPPI_CUDA_ARCH})
    if(MPPI_CUDA_ARCH_FLAGS STREQUAL "")
      message(FATAL_ERROR
        "MPPI CUDA: MPPI_CUDA_ARCH=${MPPI_CUDA_ARCH} selected no architecture. "
        "With Auto, is the NVIDIA driver available at configure time? "
        "Use -DMPPI_CUDA_ARCH=Default to build the portable gencode list.")
    endif()
  endif()

  # MPPI-Generic includes <cuda/barrier>, and libcu++ hard-#errors below sm_70.
  # CUDA_SELECT_NVCC_ARCH_FLAGS(Auto) silently falls back to *every* known
  # architecture when no GPU is visible, which drags in sm_53 and buries the real
  # cause under a wall of libcu++ template errors -- so reject it here instead.
  foreach(mppi_arch_flag IN LISTS MPPI_CUDA_ARCH_FLAGS)
    string(REGEX MATCHALL "(compute|sm)_[0-9]+" mppi_arch_names "${mppi_arch_flag}")
    foreach(mppi_arch_name IN LISTS mppi_arch_names)
      string(REGEX REPLACE "^(compute|sm)_" "" mppi_arch_sm "${mppi_arch_name}")
      if(mppi_arch_sm LESS 70)
        message(FATAL_ERROR
          "MPPI CUDA: sm_${mppi_arch_sm} is below the sm_70 that MPPI-Generic "
          "requires via <cuda/barrier>. Selected by MPPI_CUDA_ARCH="
          "${MPPI_CUDA_ARCH}: ${MPPI_CUDA_ARCH_FLAGS}")
      endif()
    endforeach()
  endforeach()

  list(APPEND CUDA_NVCC_FLAGS ${MPPI_CUDA_ARCH_FLAGS})
  message(STATUS "MPPI CUDA architecture(s): ${MPPI_CUDA_ARCH_FLAGS}")

  cuda_add_library(first_order_dubins_mppi SHARED
    src/first_order_dubins/distance_map_texture_visualizer.cu
    src/first_order_dubins/first_order_dubins_mppi_interface.cu
    src/first_order_dubins/input_collision_gate.cu
  )
  find_package(autoware_trajectory_modifier REQUIRED)
  target_include_directories(first_order_dubins_mppi PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    SYSTEM ${CUDA_INCLUDE_DIRS}
  )
  target_link_libraries(first_order_dubins_mppi
    mppi_trajectory_utils
    mppi_extensions
    rclcpp::rclcpp
    tf2_geometry_msgs::tf2_geometry_msgs
    autoware_perception_msgs::autoware_perception_msgs__rosidl_generator_cpp
    autoware_planning_msgs::autoware_planning_msgs__rosidl_generator_cpp
    autoware_vehicle_msgs::autoware_vehicle_msgs__rosidl_generator_cpp
    geometry_msgs::geometry_msgs__rosidl_generator_cpp
    nav_msgs::nav_msgs__rosidl_generator_cpp
    OpenGL::GL
    glfw
    ${CUDA_cufft_LIBRARY}
  )
  mppi_link_acados_runtime(first_order_dubins_mppi)
  set_target_properties(first_order_dubins_mppi PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    CXX_STANDARD 17
    CUDA_STANDARD 17
  )

  ament_auto_add_library(${PROJECT_NAME} SHARED
    src/first_order_dubins_mppi_cost_params_ros.cpp
    src/first_order_dubins_mppi_runtime_options_ros.cpp
    src/first_order_dubins_mppi_vehicle_params_ros.cpp
  )
  target_link_libraries(${PROJECT_NAME} first_order_dubins_mppi)
  autoware_agnocast_wrapper_setup(${PROJECT_NAME})
  mppi_link_acados_runtime(${PROJECT_NAME})

  ament_auto_add_library(autoware_mppi_trajectory_modifier_plugin SHARED
    src/trajectory_mppi_optimizer.cpp
  )
  autoware_agnocast_wrapper_setup(autoware_mppi_trajectory_modifier_plugin)
  target_link_libraries(autoware_mppi_trajectory_modifier_plugin
    first_order_dubins_mppi
    trajectory_mppi_optimizer_parameters
    ${PROJECT_NAME}
  )
  mppi_link_acados_runtime(autoware_mppi_trajectory_modifier_plugin)

  add_executable(mppi_offline_retune
    src/tools/mppi_offline_retune.cpp
  )
  add_executable(mppi_open_loop_line_sim
    src/tools/mppi_open_loop_line_sim.cpp
  )
  target_include_directories(mppi_offline_retune PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(mppi_offline_retune
    first_order_dubins_mppi
    rclcpp::rclcpp
    tf2_geometry_msgs::tf2_geometry_msgs
    autoware_perception_msgs::autoware_perception_msgs__rosidl_generator_cpp
    autoware_planning_msgs::autoware_planning_msgs__rosidl_generator_cpp
    autoware_vehicle_msgs::autoware_vehicle_msgs__rosidl_generator_cpp
    geometry_msgs::geometry_msgs__rosidl_generator_cpp
    nav_msgs::nav_msgs__rosidl_generator_cpp
  )
  mppi_link_acados_runtime(mppi_offline_retune)
  set_target_properties(mppi_offline_retune PROPERTIES
    CXX_STANDARD 17
    POSITION_INDEPENDENT_CODE ON
  )

  target_include_directories(mppi_open_loop_line_sim PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(mppi_open_loop_line_sim
    first_order_dubins_mppi
    ${PROJECT_NAME}
    rclcpp::rclcpp
    ament_index_cpp::ament_index_cpp
    tf2_geometry_msgs::tf2_geometry_msgs
    autoware_perception_msgs::autoware_perception_msgs__rosidl_generator_cpp
    autoware_planning_msgs::autoware_planning_msgs__rosidl_generator_cpp
    autoware_vehicle_msgs::autoware_vehicle_msgs__rosidl_generator_cpp
    geometry_msgs::geometry_msgs__rosidl_generator_cpp
    nav_msgs::nav_msgs__rosidl_generator_cpp
  )
  set_target_properties(mppi_open_loop_line_sim PROPERTIES
    CXX_STANDARD 17
    POSITION_INDEPENDENT_CODE ON
  )

  if(BUILD_TESTING)
    ament_find_gtest()

    ament_add_gtest(test_trajectory_mppi_optimizer test/test_trajectory_mppi_optimizer.cpp)
    target_link_libraries(test_trajectory_mppi_optimizer autoware_mppi_trajectory_modifier_plugin)
    mppi_link_acados_runtime(test_trajectory_mppi_optimizer)
    set_target_properties(test_trajectory_mppi_optimizer PROPERTIES CXX_STANDARD 17)
    set_tests_properties(test_trajectory_mppi_optimizer PROPERTIES LABELS "cpu;unit" TIMEOUT 30)

    ament_add_gtest(test_input_collision_gate test/test_input_collision_gate.cpp)
    target_link_libraries(test_input_collision_gate first_order_dubins_mppi ${CUDA_LIBRARIES})
    mppi_link_acados_runtime(test_input_collision_gate)
    set_target_properties(test_input_collision_gate PROPERTIES CXX_STANDARD 17)
    set_tests_properties(test_input_collision_gate PROPERTIES LABELS "cpu;unit" TIMEOUT 30)

    ament_add_gtest(test_first_order_dubins_mppi_interface
      test/test_first_order_dubins_mppi_interface.cpp
      ENV "GTEST_FILTER=FirstOrderDubinsMppiInterfaceGpuTest.*"
    )
    target_link_libraries(test_first_order_dubins_mppi_interface
      first_order_dubins_mppi
      mppi_trajectory_utils
      ${CUDA_LIBRARIES}
    )
    mppi_link_acados_runtime(test_first_order_dubins_mppi_interface)
    set_target_properties(test_first_order_dubins_mppi_interface PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    set_tests_properties(test_first_order_dubins_mppi_interface PROPERTIES
      LABELS "gpu"
      TIMEOUT 180
    )

    # Host cases share the CUDA-linked executables but do not require a CUDA device.
    function(mppi_add_host_cases target filter)
      set(name "${target}_cpu")
      set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${name}.gtest.xml")
      ament_add_test(${name}
        COMMAND "$<TARGET_FILE:${target}>" "--gtest_filter=${filter}"
          "--gtest_output=xml:${result}"
        OUTPUT_FILE "${CMAKE_BINARY_DIR}/ament_cmake_gtest/${name}.txt"
        RESULT_FILE "${result}"
        TIMEOUT 120)
      set_tests_properties(${name} PROPERTIES LABELS "cpu;unit;gtest")
    endfunction()
    mppi_add_host_cases(test_first_order_dubins_mppi_interface
      "-FirstOrderDubinsMppiInterfaceGpuTest.*")

    if(MPPI_BUILD_PERFORMANCE_BENCHMARKS)
      find_package(rcutils REQUIRED)
      find_package(yaml-cpp REQUIRED)
      find_package(nlohmann_json REQUIRED)
      find_package(Git QUIET)
      function(mppi_benchmark_revision source_dir output_variable)
        set(revision "unavailable")
        if(GIT_FOUND AND IS_DIRECTORY "${source_dir}")
          execute_process(COMMAND "${GIT_EXECUTABLE}" describe --always --dirty
            WORKING_DIRECTORY "${source_dir}" RESULT_VARIABLE status ERROR_QUIET
            OUTPUT_VARIABLE revision OUTPUT_STRIP_TRAILING_WHITESPACE)
          if(NOT status EQUAL 0)
            set(revision "unavailable")
          endif()
        endif()
        set(${output_variable} "${revision}" PARENT_SCOPE)
      endfunction()
      mppi_benchmark_revision("${CMAKE_CURRENT_SOURCE_DIR}" MPPI_BENCHMARK_PACKAGE_REVISION)
      mppi_benchmark_revision("${CMAKE_CURRENT_SOURCE_DIR}/../../../../vendor/mppi_generic_vendor"
        MPPI_BENCHMARK_VENDOR_REVISION)
      get_target_property(MPPI_BENCHMARK_VENDOR_DEFINITIONS MPPI::MPPI INTERFACE_COMPILE_DEFINITIONS)
      if(NOT MPPI_BENCHMARK_VENDOR_DEFINITIONS)
        set(MPPI_BENCHMARK_VENDOR_DEFINITIONS "")
      endif()
      string(TOUPPER "${CMAKE_BUILD_TYPE}" _mppi_build_type)
      set(MPPI_BENCHMARK_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${_mppi_build_type}}")
      set(MPPI_BENCHMARK_CUDA_FLAGS "${CUDA_NVCC_FLAGS};${CUDA_NVCC_FLAGS_${_mppi_build_type}}")
      configure_file(test/performance_build_info.hpp.in
        "${CMAKE_CURRENT_BINARY_DIR}/performance_build_info.hpp" @ONLY)
      configure_file(config/mppi_optimizer.param.yaml
        "${CMAKE_CURRENT_BINARY_DIR}/benchmark_optimizer.param.yaml" COPYONLY)
      configure_file(test/data/performance_vehicle.yaml
        "${CMAKE_CURRENT_BINARY_DIR}/benchmark_vehicle.yaml" COPYONLY)

      # Deliberately NOT registered with CTest/colcon test, even after opting in to the build.
      ament_add_gtest_executable(test_performance_benchmarks test/test_performance_benchmarks.cpp)
      if(NOT TARGET test_performance_benchmarks)
        message(FATAL_ERROR "The explicitly requested MPPI benchmark requires GTest")
      endif()
      target_link_libraries(test_performance_benchmarks
        first_order_dubins_mppi rcutils::rcutils ${CUDA_LIBRARIES}
        yaml-cpp nlohmann_json::nlohmann_json)
      mppi_link_acados_runtime(test_performance_benchmarks)
      target_include_directories(test_performance_benchmarks PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
      set_target_properties(test_performance_benchmarks PROPERTIES
        CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
    endif()

    # FindCUDA uses custom NVCC commands: target_compile_options with a CUDA language
    # expression never reaches them. Suppress GoogleTest's unused registration-member
    # diagnostics only for these test translation units, leaving production warnings enabled.
    cuda_add_executable(test_mppi_trajectory_validator
      test/test_trajectory_validator.cu
      OPTIONS --diag-suppress=177
    )
    target_link_libraries(test_mppi_trajectory_validator
      first_order_dubins_mppi
      ${GTEST_LIBRARIES}
      ${GTEST_MAIN_LIBRARIES}
    )
    target_include_directories(test_mppi_trajectory_validator SYSTEM PRIVATE
      ${GTEST_INCLUDE_DIRS}
    )
    mppi_link_acados_runtime(test_mppi_trajectory_validator)
    set_target_properties(test_mppi_trajectory_validator PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    ament_add_gtest_test(test_mppi_trajectory_validator
      ENV "GTEST_FILTER=TrajectoryValidatorTest.*")
    set_tests_properties(test_mppi_trajectory_validator PROPERTIES
      LABELS "gpu"
      TIMEOUT 60
    )

    mppi_add_host_cases(test_mppi_trajectory_validator "-TrajectoryValidatorTest.*")

    cuda_add_executable(test_costs
      test/test_costs.cu
      OPTIONS --diag-suppress=177
    )
    target_link_libraries(test_costs
      first_order_dubins_mppi
      ${GTEST_LIBRARIES}
      ${GTEST_MAIN_LIBRARIES}
    )
    target_include_directories(test_costs SYSTEM PRIVATE
      ${GTEST_INCLUDE_DIRS}
    )
    set_target_properties(test_costs PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    # Analytical checks remain runnable without a CUDA device; parity has its own GPU label.
    ament_add_gtest_test(test_costs ENV "GTEST_FILTER=-GpuCostEvaluation.*")
    set_tests_properties(test_costs PROPERTIES
      LABELS "cpu;cost;gtest"
      TIMEOUT 120
    )
    set(cost_gpu_result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_costs_gpu.gtest.xml")
    ament_add_test(test_costs_gpu
      COMMAND "$<TARGET_FILE:test_costs>"
        "--gtest_filter=GpuCostEvaluation.*" "--gtest_output=xml:${cost_gpu_result}"
      OUTPUT_FILE "${CMAKE_BINARY_DIR}/ament_cmake_gtest/test_costs_gpu.txt"
      RESULT_FILE "${cost_gpu_result}"
      TIMEOUT 120
    )
    set_tests_properties(test_costs_gpu PROPERTIES LABELS "cost;gpu;gtest")

    add_test(NAME test_cost_report_round_trip
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_cost_report_round_trip.py"
        "$<TARGET_FILE:test_costs>")
    set_tests_properties(test_cost_report_round_trip PROPERTIES LABELS "cpu;cost;unit" TIMEOUT 120)

    # MPPI headers define non-inline RiskMeasure functions in each CUDA translation unit.
    # Keep derivative tests in their own executable to avoid duplicate definitions at link time.
    cuda_add_executable(test_dynamics_derivative
      test/test_dynamics_derivative.cu
      OPTIONS --diag-suppress=177
    )
    target_link_libraries(test_dynamics_derivative
      first_order_dubins_mppi
      ${GTEST_LIBRARIES}
      ${GTEST_MAIN_LIBRARIES}
    )
    target_include_directories(test_dynamics_derivative SYSTEM PRIVATE
      ${GTEST_INCLUDE_DIRS}
    )
    set_target_properties(test_dynamics_derivative PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    ament_add_gtest_test(test_dynamics_derivative ENV "GTEST_FILTER=DynamicsDerivative.*")
    set_tests_properties(test_dynamics_derivative PROPERTIES
      LABELS "cpu;dynamics;gtest"
      TIMEOUT 120
    )
    set(derivative_gpu_result
      "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_dynamics_derivative_gpu.gtest.xml")
    ament_add_test(test_dynamics_derivative_gpu
      COMMAND "$<TARGET_FILE:test_dynamics_derivative>"
        "--gtest_filter=GpuDynamicsDerivative.*" "--gtest_output=xml:${derivative_gpu_result}"
      OUTPUT_FILE "${CMAKE_BINARY_DIR}/ament_cmake_gtest/test_dynamics_derivative_gpu.txt"
      RESULT_FILE "${derivative_gpu_result}"
      TIMEOUT 120
    )
    set_tests_properties(test_dynamics_derivative_gpu PROPERTIES LABELS "dynamics;gpu;gtest")

    # A separate CUDA translation unit/executable also avoids the RiskMeasure ODR issue above.
    cuda_add_executable(test_dynamics_output
      test/test_dynamics_output.cu
      OPTIONS --diag-suppress=177
    )
    target_link_libraries(test_dynamics_output
      first_order_dubins_mppi
      ${GTEST_LIBRARIES}
      ${GTEST_MAIN_LIBRARIES}
    )
    target_include_directories(test_dynamics_output SYSTEM PRIVATE
      ${GTEST_INCLUDE_DIRS}
    )
    set_target_properties(test_dynamics_output PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    ament_add_gtest_test(test_dynamics_output)
    set_tests_properties(test_dynamics_output PROPERTIES LABELS "dynamics;gpu;gtest" TIMEOUT 120)

    # Keep the descriptive .cpp filename while compiling the texture-sampling test kernels with
    # NVCC. FindCUDA treats a non-.cu source as CUDA when this property is set.
    set_source_files_properties(test/test_distance_map.cpp PROPERTIES
      CUDA_SOURCE_PROPERTY_FORMAT OBJ
    )
    cuda_add_executable(test_distance_map
      test/test_distance_map.cpp
      OPTIONS --diag-suppress=177
    )
    target_link_libraries(test_distance_map
      first_order_dubins_mppi
      ${GTEST_LIBRARIES}
      ${GTEST_MAIN_LIBRARIES}
    )
    target_include_directories(test_distance_map SYSTEM PRIVATE
      ${GTEST_INCLUDE_DIRS}
    )
    set_target_properties(test_distance_map PROPERTIES
      CXX_STANDARD 17
      CUDA_STANDARD 17
    )
    ament_add_gtest_test(test_distance_map
      ENV "GTEST_FILTER=DistanceMapGpuTest.*:DistanceMapResourceTest.*")
    set_tests_properties(test_distance_map PROPERTIES
      LABELS "gpu"
      TIMEOUT 180
    )
    mppi_add_host_cases(test_distance_map "-DistanceMapGpuTest.*:DistanceMapResourceTest.*")
  endif()

  install(TARGETS first_order_dubins_mppi mppi_offline_retune mppi_open_loop_line_sim
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(PROGRAMS
    scripts/mppi_offline_tuner.py
    scripts/mppi_debug_visualizer.py
    scripts/mppi_open_loop_line_sim_plot.py
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(MPPI_BUILD_PERFORMANCE_BENCHMARKS AND (NOT BUILD_TESTING OR NOT CUDA_AVAIL))
  message(FATAL_ERROR "MPPI benchmarks require BUILD_TESTING=ON and an available CUDA toolkit")
endif()

ament_export_include_directories(include)
if(CUDA_AVAIL)
  ament_export_libraries(first_order_dubins_mppi)
  ament_export_dependencies(MPPI-Generic OpenGL glfw3)
endif()
ament_auto_package(INSTALL_TO_SHARE config)
