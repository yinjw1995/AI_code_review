#include "mfr/mfr.h"
#include "mlog_core/mlog.h"
#include "mjson/mjson.hpp"
#include "std_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "endpoint_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include <cassert>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <fstream>

using namespace mfr;
using namespace mmemory;
using namespace mmessage;

// node
class MFFTestNode : public mfr::MFRNode {
   public:
    MFFTestNode() {}

    virtual ~MFFTestNode() {}
    
    bool on_init(mfr::MFRNodeHandle *node_handle) override {
        nh_ = node_handle;
        char *s_resource_path = std::getenv("MFF_TEST_NODE_RESOURCE_PATH");
        if (!s_resource_path || strlen(s_resource_path) == 0) {
            MLOG_ERROR("MFF: can't get the MFF_TEST_NODE_RESOURCE_PATH env variable!");
            return false;
        }
        resource_path_ = s_resource_path;
        // get param
        auto param_reader = mjson::Reader(nh_->node_param_json().c_str());
        {  // get publisher
            MFRPublisherConfig pub_debugger_config{};
            pub_debugger_config.topic_name =
                param_reader.get<std::string>("pub_debug_request", false, "/mff/debugger").c_str();
            pub_debugger_config.queue_size = 10;
            pub_debugger_config.use_shared_memory = true;
            pub_debugger_config.shared_memory_message_property = mfr::MFRMESSAGE; 
            pub_debugger_config.shared_memory_block_size = 10240;    
            debugger_publisher_ =
                nh_->communication_manager().advertise<mmessage::std_mfrmsgs::MFRMessageHeader>(
                    pub_debugger_config);
        }
        bool ret = nh_->trigger_manager().set_time_trigger(10, "mff_test_node_10hz_trigger");
        if (!ret) {
            MLOG_ERROR("set time trigger failure, exit...");
            return false;
        }
        return true;
    }

    void on_finish() override {}

    void on_running(const mfr::MFRNodeRunningInfo &info) override {
        if (info.trigger != mfr::MFRNodeTrigger::MFR_NODE_TRIGGER_TIME) return;
        MLOG_INFO("Wait for cmd!(start or s)\n");
        std::cin.clear();
        std::string cmd{};
        std::getline(std::cin,cmd);
        if(cmd == "start" || cmd == "s"){
            MLOG_INFO("get start cmd!\n");
            maf_std::Header request{};
            request.frame_id = ReadJsonFromFile();
            PublishDebuggerRequest(request);            
        }
    }

    std::string ReadJsonFromFile() {
        std::string json_file_path = resource_path_ + "/modify.json";
        std::ifstream json_file(json_file_path);
        if (!json_file.is_open() || json_file.fail() || json_file.bad()) {
            MLOG_INFO("Failed to open %s.\n", json_file_path.data());
            return "";
        }
        json_file.sync();
        std::string content((std::istreambuf_iterator<char>(json_file)),
                            (std::istreambuf_iterator<char>()));
        // remove whitespace to make it a bit more robust
        content.erase(std::remove_if(content.begin(), content.end(), ::isspace), content.end());
        return content;
    }

    void PublishDebuggerRequest(const maf_std::Header &debugger_request) {
        if (debugger_publisher_->is_paused()) return;
        mmemory::MFMemoryType debugger_requst_mem_type =
            mmemory::MFMemoryType::MF_MEMORY_TYPE_SHARED;
        mmessage::std_mfrmsgs::MFRMessageHeader msg{debugger_requst_mem_type};

        std::unique_lock<std::mutex> lock(data_mutex_);
        auto &request = debugger_request;
        msg.get_internal_data()->set_original_data(&request);
        msg.get_internal_data()->set_serialize_preprocessor([&request, &msg]() {
            mfr_cpp_struct_convert::to_mfr(request, msg);
        });
        debugger_publisher_->publish(msg);
        MLOG_INFO("MLOG PublishDebuggerRequest:%s\n", debugger_request.frame_id.c_str());
    }

   private:
    MFRSubscriber *vehicle_body_report_subscriber_{nullptr};
    MFRPublisher *debugger_publisher_{nullptr};
    std::mutex data_mutex_;
    std::string resource_path_ = "";
    mfr::MFRNodeHandle *nh_{nullptr};
};

MFR_REGISTER_NODE(MFFTestNode, "mff_test_node_type");
