find_package(GTest REQUIRED)

include(GoogleTest)
enable_testing()

configure_file(hydra_test_config.h.in hydra_test_config.h)

add_executable(
  test_${PROJECT_NAME}
  main.cpp
  eval/test_evaluation.cpp
  src/resources.cpp
  active_window/test_volumetric_window.cpp
  backend/test_deformation_interpolator.cpp
  backend/test_dsg_updater.cpp
  backend/test_external_loop_closure.cpp
  backend/test_graph_reconciler.cpp
  backend/test_merge_tracker.cpp
  backend/test_mst_factors.cpp
  backend/updates/test_generic_update_functor.cpp
  backend/updates/test_ib_objects_update_functor.cpp
  backend/updates/test_update_agents_corrector.cpp
  backend/updates/test_update_buildings_functor.cpp
  backend/updates/test_update_frontiers_functor.cpp
  backend/updates/test_update_gt_rooms_functor.cpp
  backend/updates/test_update_mesh_objects_functor.cpp
  backend/updates/test_update_objects_functor.cpp
  backend/updates/test_update_surface_places_functor.cpp
  backend/updates/test_update_places_functor.cpp
  common/test_config_utilities.cpp
  common/test_graph_update.cpp
  common/test_node_matchers.cpp
  common/test_partial_graph.cpp
  common/test_run_settings.cpp
  common/test_shared_dsg_info.cpp
  frontend/test_graph_connector.cpp
  frontend/test_mesh_compression.cpp
  frontend/test_mesh_delta_composition.cpp
  frontend/test_mesh_free_frontend.cpp
  frontend/test_mesh_object_detector.cpp
  frontend/test_surface_place_extractor.cpp
  places/test_surface_place_geometry.cpp
  frontend/test_feature_selector.cpp
  frontend/test_keyframe_selector.cpp
  input/test_camera.cpp
  input/test_image_adapters.cpp
  input/test_input_data.cpp
  input/test_input_data_io.cpp
  input/test_lidar.cpp
  input/test_sensor.cpp
  loop_closure/test_descriptor_matching.cpp
  loop_closure/test_detector.cpp
  loop_closure/test_registration.cpp
  loop_closure/test_scene_graph_descriptors.cpp
  loop_closure/test_subgraph_extraction.cpp
  odometry/test_pose_graph_from_odom.cpp
  openset/test_embedding_distances.cpp
  openset/test_vmf_distance.cpp
  openset/clustering/test_agglomerative_ib_clustering.cpp
  openset/clustering/test_vmf_clustering.cpp
  places/gvd_places/test_graph_extractor.cpp
  places/gvd_places/test_graph_extractor_utilities.cpp
  places/gvd_places/test_gvd_graph.cpp
  places/gvd_places/test_gvd_integrator.cpp
  places/gvd_places/test_gvd_merge_policies.cpp
  places/gvd_places/test_gvd_utilities.cpp
  places/test_traversability.cpp
  places/test_region_growing_traversability_clustering.cpp
  places/test_semantic_traversability_integrator.cpp
  reconstruction/test_integration_masking.cpp
  reconstruction/test_marching_cubes.cpp
  reconstruction/test_mesh_integrator.cpp
  reconstruction/test_projection_interpolators.cpp
  reconstruction/test_semantic_integrator.cpp
  reconstruction/test_tsdf_interpolators.cpp
  reconstruction/test_volumetric_map.cpp
  rooms/test_graph_clustering.cpp
  rooms/test_graph_filtration.cpp
  rooms/test_room_finder.cpp
  rooms/test_room_utilities.cpp
  utils/test_active_window_tracker.cpp
  utils/test_data_directory.cpp
  utils/test_logging.cpp
  utils/test_mesh_utilities.cpp
  utils/test_minimum_spanning_tree.cpp
  utils/test_nearest_neighbor_utilities.cpp
  utils/test_object_geometry_sampler.cpp
  utils/test_probability_utilities.cpp
  utils/test_mesh_delta_io.cpp
  utils/test_scene_graph_io.cpp
  utils/test_timing_utilities.cpp
)
target_include_directories(
  test_${PROJECT_NAME} PUBLIC include PRIVATE ${CMAKE_CURRENT_BINARY_DIR}
                                             ${PROJECT_SOURCE_DIR}/src
)
target_link_libraries(
  test_${PROJECT_NAME} ${PROJECT_NAME} GTest::gtest_main
)
gtest_add_tests(TARGET test_${PROJECT_NAME})

if(HYDRA_ENABLE_GNN)
  target_sources(
    test_${PROJECT_NAME}
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/loop_closure/test_gnn_descriptors.cpp
           ${CMAKE_CURRENT_SOURCE_DIR}/gnn/test_gnn_interface.cpp
           ${CMAKE_CURRENT_SOURCE_DIR}/gnn/test_tensor.cpp
  )
endif()

if(${HYDRA_ENABLE_ROS_INSTALL_LAYOUT})
  install(TARGETS test_${PROJECT_NAME}
          RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
  )
endif()
