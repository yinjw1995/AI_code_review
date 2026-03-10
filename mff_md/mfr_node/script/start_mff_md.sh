#!/bin/ksh
ENV_SH_FILE="${PROJECT_ROOT_DIR}/startup_config/script/env_mff_md.sh"
. $ENV_SH_FILE

cd ${MFR_TOOLS_BIN_PATH}
on -C1 -p20 ${MFR_TOOLS_BIN_PATH}/mfrlaunch --wait file -c ${mfrlaunch_yaml_file_mff_md} -m ${MFR_MASTER_URI}

