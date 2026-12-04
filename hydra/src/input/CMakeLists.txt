target_sources(
  ${PROJECT_NAME}
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/camera.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/colormapped_labels_adapter.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/data_receiver.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/image_input_filters.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/image_adapters.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/input_data.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/input_data_io.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/input_module.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/label_remapper.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/lidar.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/sensor_extrinsics.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/sensor_input_packet.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/sensor_utilities.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/sensor.cpp
)
