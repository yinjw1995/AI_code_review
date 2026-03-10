#pragma once

#include "mlog_macro.h"

#include <type_traits>
#include <memory>

namespace mlog_sedative {

std::shared_ptr<mlog::MLogManager> Endpoint::init(mlog::MLogSettings* setting) {
    static std::shared_ptr<mlog::MLogManager> ins = nullptr;
    if (setting && !ins) ins = mlog::MLogManager::make(*setting);
    return ins;
}
std::shared_ptr<mlog::MLogManager> Endpoint::get() { return init(nullptr); }

}  // namespace mlog_sedative

namespace mff {
namespace ep33l {

void mlog_init(const std::string& log_config_path) {
    // usually, project needs a mlog_init function, containning these (dont ask me why)
    mlog::MLogSettings setting{};
    setting.config_file = log_config_path;
    mlog_sedative::Endpoint::init(&setting);
}

}  // namespace ep33l
}  // namespace mff