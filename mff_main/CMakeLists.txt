cmake_minimum_required(VERSION 3.15)
project(mff_main_node)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_INSTALL_RPATH "$ORIGIN")

file(GLOB_RECURSE CPP_FILES ${CMAKE_CURRENT_LIST_DIR}/mfr_node/src/*.cpp)
file(GLOB_RECURSE SM_CPP_FILES ${CMAKE_CURRENT_LIST_DIR}/state_machine/*.cpp)
list(APPEND CPP_FILES ${SM_CPP_FILES})

add_library(${PROJECT_NAME} SHARED ${CPP_FILES})

target_compile_options(${PROJECT_NAME} PRIVATE -Wfatal-errors -Wall -Werror)

target_include_directories(${PROJECT_NAME} PUBLIC
${CMAKE_SOURCE_DIR}/.generated/include
${CMAKE_CURRENT_LIST_DIR}/mfr_node/include/
${CMAKE_CURRENT_LIST_DIR}/state_machine/include/
${CMAKE_CURRENT_LIST_DIR}/state_machine/
)

# set_target_properties(${PROJECT_NAME} PROPERTIES 
#     VERSION ${PROJ_VERSION_CORE}
#     SOVERSION ${PROJ_VERSION_MAJOR}
# )

target_link_libraries(${PROJECT_NAME} PUBLIC
  # mff_common
  generated_core_mainfunc
  # mff_mfrmsgs
  main_func_core
  common_core
  ${CONAN_LIBS_MF_MFRUNTIME}
  ${CONAN_LIBS_EIGEN}
  ${CONAN_LIBS_MF_MTIME_CUSTOMIZE_TIMELINE}
  ${CONAN_LIBS_MAF_INTERFACE}
  ${CONAN_LIBS_MAF_INTERFACE_LITE}
  ${CONAN_LIBS_MF_MMEMORY}
  ${CONAN_LIBS_MF_MLOG_CORE}
  ${CONAN_LIBS_MF_MTIME_CORE}
  ${CONAN_LIBS_YAML-CPP}
  
  ${CONAN_LIBS_MSF_INTERFACE}
  ${CONAN_LIBS_MDK}
  ${CONAN_LIBS_MOMENTA_DATA_MODEL}
  ${CONAN_LIBS_MF_MJSON}
  ${CONAN_LIBS_MF_MTASKFLOW}
  ${CONAN_LIBS_YYJSON}
  ${CONAN_LIBS_MATCHING_DATA_MODEL}
)

if (BUILD_TEST_NODE)
   add_definitions(-DMFF_DEBUGGER_ON)
endif ()

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_SBINDIR}
)

ADD_CUSTOM_COMMAND(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND python3 ${CMAKE_SOURCE_DIR}/tool/symbol_check/symbol_check.py --so_lib_path $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Finding undefined function symbols using nm ..."
)