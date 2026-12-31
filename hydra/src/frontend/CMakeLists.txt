target_sources(
  ${PROJECT_NAME}
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/delta_mesh_compression.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/deformation_graph_builder.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/graph_builder.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/graph_connector.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/gvd_place_extractor.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/feature_selector.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/frontier_extractor.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/keyframe_selector.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/mesh_compression.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/mesh_delta_clustering.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/mesh_object_detector.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/place_mesh_connector.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/surface_place_extractor.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/surface_place_regions.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/traversability_place_extractor.cpp
)
