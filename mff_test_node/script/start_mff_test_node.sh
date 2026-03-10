#!/bin/ksh
ENV_SH_FILE="${PROJECT_ROOT_DIR}/startup_config/script/env_mff_test_node.sh"
. $ENV_SH_FILE

cd ${MFR_TOOLS_BIN_PATH}
on -C6 -p20 ./mfrlaunch --wait file -c ${mfrlaunch_yaml_file_mff_test_node} -m ${MFR_MASTER_URI}