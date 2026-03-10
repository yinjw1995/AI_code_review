
cmake_minimum_required (VERSION 3.0)

project(mff_tmas)

set(CMAKE_INSTALL_SBINDIR "sbin" CACHE PATH "")

if (BUILD_EP33L_A OR BUILD_EP33L_B OR BUILD_MFF_MSG_ONLY)
    execute_process(
        COMMAND mkdir -p /var/mph_data/PIE-EP2
    )
    execute_process(
        COMMAND rm /var/mph_data/PIE-EP2/SW021_RPXX
    )
    execute_process(
        COMMAND ln -s ${CONAN_PIE_ROOT} /var/mph_data/PIE-EP2/SW021_RPXX
    )
endif()


add_subdirectory(mff_common)
# add_subdirectory(mff_message)

IF(BUILD_EP33L_B)
    ADD_DEFINITIONS(-DEP33L_B)
ENDIF(BUILD_EP33L_B)

if (NOT BUILD_MFF_MSG_ONLY)
    add_subdirectory(mff_main)
    #  add_subdirectory(mff_rte)
    #  add_subdirectory(mff_soa)
    #  add_subdirectory(mff_ce)
     if(BUILD_MD)
      add_subdirectory(mff_md)
     endif()
endif()


message(STATUS "CMAKE_CURRENT_LIST_DIR is set to: ${CMAKE_CURRENT_LIST_DIR}")

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/mff_main/mfr_node/resource/
  DESTINATION resource
)