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
  add_test(NAME contract_abi_v6 COMMAND test_contract)
endif()

if(BUILD_TESTING AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_library(base_probe MODULE test/base_plugin.cpp)
  set_target_properties(base_probe PROPERTIES CXX_VISIBILITY_PRESET hidden)
  add_executable(test_base test/test_base.cpp)
  foreach(target base_probe test_base)
    target_link_libraries(${target} PRIVATE ${PROJECT_NAME})
    target_compile_options(${target} PRIVATE -UNDEBUG)
  endforeach()
  target_link_libraries(test_base PRIVATE ${CMAKE_DL_LIBS})
  add_test(NAME algorithm_base_dlopen COMMAND test_base $<TARGET_FILE:base_probe>)
endif()
