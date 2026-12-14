cmake_minimum_required(VERSION 3.18)
project(unistackbot_contract VERSION 5.0.0 LANGUAGES CXX)

add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT contractTargets)
install(EXPORT contractTargets NAMESPACE unistackbot_contract::
  DESTINATION lib/cmake/${PROJECT_NAME})
install(FILES cmake/unistackbot_algorithm_abi_manifest.cmake DESTINATION lib/cmake/${PROJECT_NAME})

include(CMakePackageConfigHelpers)
function(install_config name version)
  set(dest lib/cmake/${name})
  configure_package_config_file(cmake/${name}Config.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/${name}Config.cmake" INSTALL_DESTINATION ${dest})
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/${name}ConfigVersion.cmake"
    VERSION ${version} COMPATIBILITY SameMajorVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${name}Config.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/${name}ConfigVersion.cmake" DESTINATION ${dest})
endfunction()
install_config(${PROJECT_NAME} ${PROJECT_VERSION})
install_config(unistackbot_algorithm_contract 0.5.0)

install(FILES package.xml DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_contract test/test_contract.cpp)
  target_link_libraries(test_contract PRIVATE ${PROJECT_NAME})
  add_test(NAME contract_abi_v5 COMMAND test_contract)
endif()
