#include "md_node.h"
#include "md_core.h"

#include "common_utils.h"

using namespace mfr;
using namespace mff::utils;

namespace mff {
namespace md {

bool MFFMDNode::on_init(mfr::MFRNodeHandle *nh) {
    message_trigger_runonce_ = false;
    return on_md_node_init(nh);
}

void MFFMDNode::on_running(const mfr::MFRNodeRunningInfo &info) {
    std::lock_guard<std::mutex> guard{mt_};  // MFR baby calm down

    if (info.trigger == MFR_NODE_TRIGGER_MESSAGE) {
        auto iter = subscriber_map_.find(info.topic_name);
        if (iter != subscriber_map_.end()) {
            iter->second(info);
        }
    } else if (info.trigger == MFR_NODE_TRIGGER_TIME) {
        MFFMDCore::Instance().RunOnce();
    }

    EventLoop::deferred().sync();
}

MFR_REGISTER_NODE(MFFMDNode, "mff_md_node_type");

}  // namespace md
}  // namespace mff
