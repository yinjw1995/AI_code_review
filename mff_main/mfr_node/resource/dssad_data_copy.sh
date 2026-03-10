export dssad_root_dir=/opt/m/share/dssad
export cfdi_dssad_wsbag_dir=/opt/m/share/wsbag2/high_pri

if [ ! -d ${dssad_root_dir} ]; then
    mkdir -p ${dssad_root_dir}
fi

if [ -d ${cfdi_dssad_wsbag_dir} ]; then
    for dssad_wsbag_name in `ls ${cfdi_dssad_wsbag_dir}`
    do
        if [ ! -d  ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name} ]; then
            continue
        fi
        dssad_wsbag_dir=${dssad_root_dir}/${dssad_wsbag_name}
        if [ ! -d ${dssad_wsbag_dir} ]; then
            mkdir -p ${dssad_wsbag_dir}
            mkdir -p ${dssad_wsbag_dir}/help
            mkdir -p ${dssad_wsbag_dir}/rte
            mkdir -p ${dssad_wsbag_dir}/maf
            mkdir -p ${dssad_wsbag_dir}/image
        fi
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/meta ${dssad_wsbag_dir}/
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/good_flag ${dssad_wsbag_dir}/
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/help/ws_recorder_config.json ${dssad_wsbag_dir}/help/
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/rte/RTE_DATA.* ${dssad_wsbag_dir}/rte/
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/maf/MAF_DATA.* ${dssad_wsbag_dir}/maf/
        cp ${cfdi_dssad_wsbag_dir}/${dssad_wsbag_name}/image/F100_front_wide.* ${dssad_wsbag_dir}/image/
    done
fi
