target_sources(
  ${PROJECT_NAME}
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/place_evaluator.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/place_metrics.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/room_evaluator.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/room_io.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/room_metrics.cpp
)

if(HYDRA_BUILD_EVALUATION)
  find_package(CLI11 CONFIG REQUIRED)
  add_executable(region_clustering_benchmark region_clustering_benchmark.cpp)
  target_link_libraries(region_clustering_benchmark PRIVATE hydra::hydra CLI11::CLI11)
  set(HYDRA_EVAL_INSTALL_DIR ${CMAKE_INSTALL_BINDIR})
  find_package(ament_cmake_core QUIET)
  if(ament_cmake_core_FOUND)
    set(HYDRA_EVAL_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/hydra)
  endif()

  install(TARGETS region_clustering_benchmark RUNTIME DESTINATION ${HYDRA_EVAL_INSTALL_DIR})
endif()
