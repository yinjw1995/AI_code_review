#!/bin/bash 
# use this script only in x86 platform for playback or simulation
PROJECT_ROOT_DIR=/home/ros/Downloads
MFRUNTIME_DIR_PATH=/home/ros/catkin_ws/src/maf_common/thirdparty/mfr-release
export MFRUNTIME_BINARY_PATH=${MFRUNTIME_DIR_PATH}/tools/mfrtools/bin/Linux-x86_64-gcc5.4
export MFF_RESOURCE_PATH=${PROJECT_ROOT_DIR}/MFF/resource
export MFF_MAIN_LIBRARY=${PROJECT_ROOT_DIR}/MFF/lib/libmff_main_node.so
export LD_LIBRARY_PATH=${PROJECT_ROOT_DIR}/MFF/common/lib:${PROJECT_ROOT_DIR}/MFF/lib:${LD_LIBRARY_PATH}
export LOG_CONFIG_DIR=/tmp

export mfrlaunch_yaml_file_mff_main=${MFF_RESOURCE_PATH}/launch_mff_main.yaml
${MFRUNTIME_BINARY_PATH}/mfrlaunch --wait file -c ${mfrlaunch_yaml_file_mff_main} -m mfrrpc://127.0.0.1:11300

