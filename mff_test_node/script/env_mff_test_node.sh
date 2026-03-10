#!/bin/ksh
export MFF_TEST_NODE_RESOURCE_PATH=${PROJECT_ROOT_DIR}/mff/resource
export MFF_TEST_NODE_LIBRARY=${PROJECT_ROOT_DIR}/mff/lib/libmff_test_node.so
export LD_LIBRARY_PATH=${PROJECT_ROOT_DIR}/mff/lib:${LD_LIBRARY_PATH}
export mfrlaunch_yaml_file_mff_test_node=${MFF_TEST_NODE_RESOURCE_PATH}/launch_mff_test_node.yaml