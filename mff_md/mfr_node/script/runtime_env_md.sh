#!/bin/bash

set -euo pipefail

#export MFR_IP="127.0.0.1"

export PWD="$( cd "$( dirname "${BASH_SOURCE[0]}" )/" && pwd -P )"
export DEPLOY_ROOT=$(realpath ${PWD}/../../..)
echo "DEPLOY_ROOT: ${DEPLOY_ROOT}"
ls -alh ${DEPLOY_ROOT}/common/bin/mfrlaunch

export MODULE_ROOT_DIR=$(realpath ${PWD}/..)
echo "MODULE_ROOT_DIR: ${MODULE_ROOT_DIR}"

export COMMON_LIB_DIR=${DEPLOY_ROOT}/common/lib
export MODULE_LIB_DIR=${MODULE_ROOT_DIR}/lib
export LD_LIBRARY_PATH=${MODULE_LIB_DIR}:${COMMON_LIB_DIR}:${LD_LIBRARY_PATH:-}
echo "LD_LIBRARY_PATH: ${LD_LIBRARY_PATH}"

export COMMON_BIN_DIR=${DEPLOY_ROOT}/common/bin
export MODULE_BIN_DIR=${MODULE_ROOT_DIR}/bin
export PATH=${MODULE_BIN_DIR}:${COMMON_BIN_DIR}:${PATH:-}
echo "PATH: ${PATH}"

export MFF_MD_LIBRARY=${MODULE_LIB_DIR}/libmff_md_node.so
export MFF_MD_RESOURCE_PATH=${MODULE_ROOT_DIR}/resource
ls -alh ${MFF_MD_LIBRARY}
