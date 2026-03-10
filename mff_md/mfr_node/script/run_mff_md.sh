#!/bin/bash

set -euo pipefail

export PWD="$( cd "$( dirname "${BASH_SOURCE[0]}" )/" && pwd -P )"
. ${PWD}/runtime_env_md.sh

export YAML_PATH=${MODULE_ROOT_DIR}/resource/launch_mff_md.yaml
(set -x; mfrlaunch file -m mfrrpc://${MFR_IP}:11300 -c ${YAML_PATH})