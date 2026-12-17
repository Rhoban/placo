cmake_minimum_required(VERSION 3.10)
project(placo)

option(PLACO_BUILD_PYTHON "Build the Python bindings (placo module, stubs and placo_utils)" ON)

find_package(coal REQUIRED)

# tinyxml2: its CMake package, or pkg-config (some distributions, e.g. Ubuntu 22.04's libtinyxml2-dev, don't provide
# the CMake package)
find_package(tinyxml2 CONFIG QUIET)
if (TARGET tinyxml2::tinyxml2)
  set(PLACO_TINYXML2_TARGET tinyxml2::tinyxml2)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(TINYXML2 REQUIRED IMPORTED_TARGET tinyxml2)
  set(PLACO_TINYXML2_TARGET PkgConfig::TINYXML2)
endif()

# Enable C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Maybe this should not be done globally but only for placo's targets
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC")

if ("${CMAKE_LIBRARY_OUTPUT_DIRECTORY}" STREQUAL "")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR})
endif()


# Eigen 3.4 or later, Eigen 5 included: no version is given to find_package, which would require the same major version
find_package (Eigen3 REQUIRED NO_MODULE)
if (Eigen3_VERSION VERSION_LESS 3.4)
  message(FATAL_ERROR "PlaCo requires Eigen 3.4 or later (found ${Eigen3_VERSION})")
endif()

add_library(libplaco SHARED
    # Robot model
    src/placo/model/robot_wrapper.cpp
    src/placo/model/spatial.cpp
    src/placo/model/joint.cpp
    src/placo/model/model.cpp
    src/placo/model/algorithms.cpp
    src/placo/model/geometry.cpp
    src/placo/model/urdf.cpp
    src/placo/model/mjcf.cpp

    # Humanoid
    src/placo/humanoid/humanoid_robot.cpp
    src/placo/humanoid/humanoid_parameters.cpp
    src/placo/humanoid/foot_trajectory.cpp
    src/placo/humanoid/swing_foot.cpp
    src/placo/humanoid/swing_foot_quintic.cpp
    src/placo/humanoid/swing_foot_cubic.cpp
    src/placo/humanoid/kick.cpp
    src/placo/humanoid/footsteps_planner.cpp
    src/placo/humanoid/footsteps_planner_naive.cpp
    src/placo/humanoid/footsteps_planner_repetitive.cpp
    src/placo/humanoid/walk_pattern_generator.cpp
    src/placo/humanoid/walk_tasks.cpp
    src/placo/humanoid/lipm.cpp
    src/placo/humanoid/dummy_walk.cpp

    # Tools
    src/placo/tools/axises_mask.cpp
    src/placo/tools/utils.cpp
    src/placo/tools/prioritized.cpp
    src/placo/tools/cubic_spline.cpp
    src/placo/tools/cubic_spline_3d.cpp
    src/placo/tools/directions.cpp
    src/placo/tools/polynom.cpp
    src/placo/tools/segment.cpp

    # Problem formulation
    src/placo/problem/problem.cpp
    src/placo/problem/qp_error.cpp
    src/placo/problem/variable.cpp
    src/placo/problem/expression.cpp
    src/placo/problem/integrator.cpp
    src/placo/problem/problem_polynom.cpp
    src/placo/problem/constraint.cpp
    src/placo/problem/polygon_constraint.cpp
    src/placo/problem/sparsity.cpp
    src/placo/problem/sparse_elimination.cpp

    # Kinematics QP solver
    src/placo/kinematics/kinematics_solver.cpp
    src/placo/kinematics/task.cpp
    src/placo/kinematics/position_task.cpp
    src/placo/kinematics/orientation_task.cpp
    src/placo/kinematics/centroidal_momentum_task.cpp
    src/placo/kinematics/frame_task.cpp
    src/placo/kinematics/relative_position_task.cpp
    src/placo/kinematics/relative_orientation_task.cpp
    src/placo/kinematics/relative_frame_task.cpp
    src/placo/kinematics/com_task.cpp
    src/placo/kinematics/distance_task.cpp
    src/placo/kinematics/joints_task.cpp
    src/placo/kinematics/gear_task.cpp
    src/placo/kinematics/wheel_task.cpp
    src/placo/kinematics/regularization_task.cpp
    src/placo/kinematics/manipulability_task.cpp
    src/placo/kinematics/kinetic_energy_regularization_task.cpp
    src/placo/kinematics/constraint.cpp
    src/placo/kinematics/avoid_self_collisions_constraint.cpp
    src/placo/kinematics/com_polygon_constraint.cpp
    src/placo/kinematics/joint_space_half_spaces_constraint.cpp
    src/placo/kinematics/cone_constraint.cpp
    src/placo/kinematics/yaw_constraint.cpp
    src/placo/kinematics/distance_constraint.cpp
    src/placo/kinematics/axis_align_task.cpp

    # Dynamics QP solver
    src/placo/dynamics/task.cpp
    src/placo/dynamics/position_task.cpp
    src/placo/dynamics/orientation_task.cpp
    src/placo/dynamics/frame_task.cpp
    src/placo/dynamics/relative_position_task.cpp
    src/placo/dynamics/relative_orientation_task.cpp
    src/placo/dynamics/relative_frame_task.cpp
    src/placo/dynamics/joints_task.cpp
    src/placo/dynamics/torque_task.cpp
    src/placo/dynamics/gear_task.cpp
    src/placo/dynamics/com_task.cpp
    src/placo/dynamics/contacts.cpp
    src/placo/dynamics/dynamics_solver.cpp
    src/placo/dynamics/constraint.cpp
    src/placo/dynamics/avoid_self_collisions_constraint.cpp
)

add_library(placo::placo ALIAS libplaco)
set_target_properties(libplaco PROPERTIES EXPORT_NAME placo)

# The headers need C++17, which consumers of the target must also use
target_compile_features(libplaco PUBLIC cxx_std_17)

target_include_directories(libplaco PUBLIC 
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src> 
  $<INSTALL_INTERFACE:include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)

# qpmad QP solver (header-only, vendored, see thirdparty/qpmad/README.md). It is installed under include/placo so
# that it cannot overwrite another qpmad installed in the same prefix
target_include_directories(libplaco SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/qpmad/include>
  $<INSTALL_INTERFACE:include/placo/thirdparty>)

# nlohmann/json (header-only, vendored, see thirdparty/nlohmann_json/README.md), used by the sources only
target_include_directories(libplaco SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/nlohmann_json/include)

# Must be kept in line with the dependencies found in cmake/placoConfig.cmake.in. Only Eigen is used by the headers
target_link_libraries(libplaco
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    coal::coal
    ${PLACO_TINYXML2_TARGET}
)

if(TARGET rhoban_utils)
  message("Placo: Rhoban utils is present, enabling it")
  target_compile_definitions(libplaco PUBLIC -DHAVE_RHOBAN_UTILS)
  target_link_libraries(libplaco PUBLIC rhoban_utils)
endif ()

if (APPLE)
set_target_properties(libplaco PROPERTIES INSTALL_RPATH "@loader_path")
else()
set_target_properties(libplaco PROPERTIES INSTALL_RPATH "\$ORIGIN")
endif()

install(DIRECTORY src/placo DESTINATION include FILES_MATCHING PATTERN "*.h")
install(DIRECTORY thirdparty/qpmad/include/qpmad DESTINATION include/placo/thirdparty)
install(FILES thirdparty/qpmad/LICENSE thirdparty/qpmad/NOTICE DESTINATION include/placo/thirdparty/qpmad)

# A rhoban_utils built in the same tree (e.g. a Rhoban workspace) is in no export set, so libplaco can't be exported
# with it: the library is then installed without the CMake package
if (TARGET rhoban_utils)
  install(TARGETS libplaco DESTINATION lib)
else()
  include(CMakePackageConfigHelpers)

  install(TARGETS libplaco EXPORT placoTargets DESTINATION lib)
  install(EXPORT placoTargets NAMESPACE placo:: DESTINATION lib/cmake/placo)
  configure_package_config_file(cmake/placoConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/placoConfig.cmake
    INSTALL_DESTINATION lib/cmake/placo)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/placoConfig.cmake DESTINATION lib/cmake/placo)
endif()

if (PLACO_BUILD_PYTHON)
set(CMAKE_SHARED_MODULE_PREFIX "")

find_package(eigenpy REQUIRED)

# After eigenpy, whose CMake modules set it to the Python site-packages directory
if (NOT PYTHON_SITELIB)
set(PYTHON_SITELIB "lib")
endif()

find_package(Python3 REQUIRED)
find_package(Boost COMPONENTS python REQUIRED)
find_package(Python REQUIRED COMPONENTS Interpreter)

add_library(placo MODULE 
    bindings/expose-eigen.cpp
    bindings/expose-tools.cpp
    bindings/expose-problem.cpp
    bindings/expose-footsteps.cpp
    bindings/expose-robot-wrapper.cpp
    bindings/expose-parameters.cpp
    bindings/expose-kinematics.cpp
    bindings/expose-walk-pattern-generator.cpp
    bindings/expose-dynamics.cpp
    bindings/module.cpp
)
set_target_properties(placo PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB})
target_compile_definitions(placo PUBLIC -DBOOST_DISABLE_PRAGMA_MESSAGE)

target_link_libraries(placo ${Boost_LIBRARIES} ${PYTHON_LIBRARIES} libplaco eigenpy::eigenpy)
target_include_directories(placo PRIVATE ${PYTHON_INCLUDE_DIRS})

# The numpy headers must be the ones of the numpy used at runtime (the Python include directory can contain the
# headers of another numpy, e.g. the system one, with a different ABI)
execute_process(
    COMMAND ${Python_EXECUTABLE} -c "import numpy; print(numpy.get_include())"
    OUTPUT_VARIABLE NUMPY_INCLUDE_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE NUMPY_INCLUDE_RESULT)
if (NUMPY_INCLUDE_RESULT EQUAL 0)
  target_include_directories(placo BEFORE PRIVATE ${NUMPY_INCLUDE_DIR})
endif()

add_custom_command(
    TARGET placo POST_BUILD
    COMMAND doxystub
        --module placo
        --doxygen_directory "${CMAKE_CURRENT_SOURCE_DIR}"
        --output "${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo.pyi"
    WORKING_DIRECTORY "${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}"
    COMMENT "Generating stubs..."
)

ADD_CUSTOM_TARGET(placo_utils_files ALL
                  COMMAND ${CMAKE_COMMAND} -E copy_directory
                  ${CMAKE_CURRENT_SOURCE_DIR}/python/placo_utils
                  ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo_utils
                  )

if (APPLE)
set_target_properties(placo PROPERTIES INSTALL_RPATH "@loader_path/../..")
else()
set_target_properties(placo PROPERTIES INSTALL_RPATH "\$ORIGIN/../..")
endif()

install(TARGETS placo DESTINATION ${PYTHON_SITELIB})
install(FILES ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo.pyi DESTINATION ${PYTHON_SITELIB})
install(DIRECTORY ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo_utils DESTINATION ${PYTHON_SITELIB})
endif()
