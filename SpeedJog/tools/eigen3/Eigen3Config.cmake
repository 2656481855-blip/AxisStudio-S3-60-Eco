# FCL and the controller must share the project's existing Eigen ABI/extensions.
get_filename_component(EIGEN3_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../controller/eigen" ABSOLUTE)
set(EIGEN3_INCLUDE_DIRS "${EIGEN3_INCLUDE_DIR}")
set(Eigen3_FOUND TRUE)
if(NOT TARGET Eigen3::Eigen)
  add_library(Eigen3::Eigen INTERFACE IMPORTED)
  set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${EIGEN3_INCLUDE_DIR}")
endif()
