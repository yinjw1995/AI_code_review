export MFR_IP=127.0.0.1
export MFR_MASTER_URI=mfrrpc://127.0.0.1:2211  
export MFF_RESOURCE_PATH=/app/m/modules/MFF/resource
export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/app/m/modules/MFF/lib:/app/m/common/lib
../sbin/mff_rte_node_test
