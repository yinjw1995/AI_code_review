#pragma once

#include "common_defines.h"
#include "core_mfr_node.h"

namespace mff {
namespace md {

class MFFMDNode : public MffMdCoreNode {
   public:
    bool on_init(mfr::MFRNodeHandle *nh) override;
    void on_running(const mfr::MFRNodeRunningInfo &info) override;

   private:
    // NOTE: generate by mtes tools, just some subers which are not NodesStatus type
    void build_sub_topics(mfr::MFRCommunicationManager &cm, const JsonReader &root) override;

    // NOTE: just some subers which are not NodesStatus type
    #include "generated_md_node.h"
};

}  // namespace md
}  // namespace mff
