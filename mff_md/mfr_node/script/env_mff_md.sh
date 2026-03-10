#!/bin/ksh
export MFF_MD_RESOURCE_PATH=${PROJECT_ROOT_DIR}/mff/resource
export MFF_MD_LIBRARY=${PROJECT_ROOT_DIR}/mff/lib/libmff_md_node.so
export LD_LIBRARY_PATH=${PROJECT_ROOT_DIR}/mff/lib:${LD_LIBRARY_PATH}

export mfrlaunch_yaml_file_mff_md=${MFF_MD_RESOURCE_PATH}/launch_mff_md.yaml