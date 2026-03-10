/**********************************************
 *  此部分主要用于4.0的灰度支持 & 扩展二次开发的，兼容
 *
 * *******************************************/
#pragma once

#include <string>

namespace mff {
namespace ep33l {
namespace main {

/// @brief 解耦root的init功能，移植到这里
/// @param base_config_file core 中的配置文件，extra_config_file adaptor 层的配置文件
/// @return 0正常 其它异常
int SystemInit();

/// @brief 定时执行
/// @return
int SystemRunOnce();

}  // namespace main
}  // namespace ep33l
}  // namespace mff
