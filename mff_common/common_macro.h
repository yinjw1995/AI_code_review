#pragma once
#include "mmemory/mmemory.h"
#include "time.h"
#include "maf_interface_lite_convert/maf_adas.hpp"
using namespace mmemory;

#define STR(ITEM) #ITEM

#define DECLARE_SUB(TYPE_NAME)                                                                 \
    std::function<void(std::shared_ptr<DATA(TYPE_NAME)> &)> Sub##TYPE_NAME##Callback{};        \
    mfr::MFRSubscriber *sub_##TYPE_NAME##_;                                                    \
    void Received##TYPE_NAME() {                                                               \
        if (sub_##TYPE_NAME##_->size() >= 3)                                                   \
            MFF_LOG_WARN("MFF => " STR(TYPE_NAME) " queue size is a bit exceeding: %u .\n",  \
                         sub_##TYPE_NAME##_->size());                                          \
        while (!sub_##TYPE_NAME##_->empty()) {                                                 \
            auto msg = sub_##TYPE_NAME##_->pop<MFR(TYPE_NAME)>();                              \
            if (!Sub##TYPE_NAME##Callback) continue;                                           \
            auto msg_data_ptr = msg.get_internal_data()->get_original_data<DATA(TYPE_NAME)>(); \
            if (msg_data_ptr == nullptr) {                                                     \
                msg_data_ptr = std::make_shared<DATA(TYPE_NAME)>();                            \
                mfr_cpp_struct_convert::from_mfr(msg, *msg_data_ptr);                          \
            }                                                                                  \
            FUNCTION_COSTTIME_MONITOR(Sub##TYPE_NAME##Callback(msg_data_ptr));                 \
        }                                                                                      \
    }

#define DECLARE_PUB(TYPE_NAME) mfr::MFRPublisher *pub_##TYPE_NAME##_;

// "param_reader", "nh", OBJECT_CLASS and OBJECT_INSTANCE must be defined beforehand
#define REG_SUB(TYPE_NAME, THREAD_TAG, QUEUE_SIZE)                                          \
    mfr::MFRSubscriberConfig sub_##TYPE_NAME##_config{};                                    \
    sub_##TYPE_NAME##_config.topic_name =                                                   \
        param_reader.get<std::string>(SUB_TAG(TYPE_NAME), false, TOPIC(TYPE_NAME)).c_str(); \
    sub_##TYPE_NAME##_config.queue_size = QUEUE_SIZE;                                       \
    sub_##TYPE_NAME##_config.thread_tag = THREAD_TAG;                                       \
    sub_##TYPE_NAME##_config.callback = std::bind(&THIS_CLASS::Received##TYPE_NAME, this);  \
    sub_##TYPE_NAME##_ =                                                                    \
        nh->communication_manager().subscribe<MFR(TYPE_NAME)>(sub_##TYPE_NAME##_config);    \
    Sub##TYPE_NAME##Callback =                                                              \
        std::bind(&OBJECT_CLASS::Process##TYPE_NAME, &OBJECT_INSTANCE, std::placeholders::_1);

#define REG_SHM_SUB(TYPE_NAME, THREAD_TAG, QUEUE_SIZE)                                      \
    mfr::MFRSubscriberConfig sub_##TYPE_NAME##_config{};                                    \
    sub_##TYPE_NAME##_config.topic_name =                                                   \
        param_reader.get<std::string>(SUB_TAG(TYPE_NAME), false, TOPIC(TYPE_NAME)).c_str(); \
    sub_##TYPE_NAME##_config.queue_size = QUEUE_SIZE;                                       \
    sub_##TYPE_NAME##_config.thread_tag = THREAD_TAG;                                       \
    sub_##TYPE_NAME##_config.use_shared_memory = true;                                      \
    sub_##TYPE_NAME##_config.callback = std::bind(&THIS_CLASS::Received##TYPE_NAME, this);  \
    sub_##TYPE_NAME##_ =                                                                    \
        nh->communication_manager().subscribe<MFR(TYPE_NAME)>(sub_##TYPE_NAME##_config);    \
    Sub##TYPE_NAME##Callback =                                                              \
        std::bind(&OBJECT_CLASS::Process##TYPE_NAME, &OBJECT_INSTANCE, std::placeholders::_1);

// "param_reader", "nh" and OBJECT_INSTANCE must be defined beforehand
#define REG_PUB(TYPE_NAME, QUEUE_SIZE, BLOCK_SIZE)                                                        \
    mfr::MFRPublisherConfig pub_##TYPE_NAME##_config{};                                       \
    pub_##TYPE_NAME##_config.topic_name =                                                     \
        param_reader.get<std::string>(PUB_TAG(TYPE_NAME), false, TOPIC(TYPE_NAME)).c_str();   \
    pub_##TYPE_NAME##_config.queue_size = QUEUE_SIZE;                                         \
    pub_##TYPE_NAME##_config.shared_memory_block_size = BLOCK_SIZE;                           \
    pub_##TYPE_NAME##_ =                                                                      \
        nh->communication_manager().advertise<MFR(TYPE_NAME)>(pub_##TYPE_NAME##_config);      \
    OBJECT_INSTANCE.Pub##TYPE_NAME##Callback = [this](const DATA(TYPE_NAME) & data) -> void { \
        if (pub_##TYPE_NAME##_) {                                                             \
            MFR(TYPE_NAME) msg{};                                                             \
            msg.get_internal_data()->set_original_data(&data);                                \
            msg.get_internal_data()->set_serialize_preprocessor(                              \
                [&data, &msg]() { mfr_cpp_struct_convert::to_mfr(data, msg); });              \
            pub_##TYPE_NAME##_->publish(msg);                                                 \
        }                                                                                     \
    }

#define REG_SHM_PUB(TYPE_NAME, QUEUE_SIZE, BLOCK_SIZE)                                        \
    mfr::MFRPublisherConfig pub_##TYPE_NAME##_config{};                                       \
    pub_##TYPE_NAME##_config.topic_name =                                                     \
        param_reader.get<std::string>(PUB_TAG(TYPE_NAME), false, TOPIC(TYPE_NAME)).c_str();   \
    pub_##TYPE_NAME##_config.use_shared_memory = true;                                        \
    pub_##TYPE_NAME##_config.shared_memory_block_size = BLOCK_SIZE;                           \
    pub_##TYPE_NAME##_config.shared_memory_message_property = mfr::MFRMESSAGE;                \
    pub_##TYPE_NAME##_config.queue_size = QUEUE_SIZE;                                         \
    pub_##TYPE_NAME##_ =                                                                      \
        nh->communication_manager().advertise<MFR(TYPE_NAME)>(pub_##TYPE_NAME##_config);      \
    OBJECT_INSTANCE.Pub##TYPE_NAME##Callback = [this](const DATA(TYPE_NAME) & data) -> void { \
        if (pub_##TYPE_NAME##_) {                                                             \
            MFR(TYPE_NAME) msg{mmemory::MF_MEMORY_TYPE_SHARED};                               \
            msg.get_internal_data()->set_original_data(&data);                                \
            msg.get_internal_data()->set_serialize_preprocessor(                              \
                [&data, &msg]() { mfr_cpp_struct_convert::to_mfr(data, msg); });              \
            pub_##TYPE_NAME##_->publish(msg);                                                 \
        }                                                                                     \
    }

// Following macros are for CALLBACK definition:
#define DECLARE_SUB_CALLBACK(TYPE_NAME) \
    void Process##TYPE_NAME(std::shared_ptr<DATA(TYPE_NAME)> &data)

#define DECLARE_PUB_CALLBACK(TYPE_NAME)                                              \
    std::function<void(const DATA(TYPE_NAME) & data)> Pub##TYPE_NAME##Callback =     \
        [](const DATA(TYPE_NAME) & data) -> void {                                   \
        MLOG_WARN("Callback for publishing " STR(TYPE_NAME) " is not initialized."); \
    };

#define PUBLISH(TYPE_NAME, DATA) Pub##TYPE_NAME##Callback(DATA);

// Customized CB for subscriber, for example accepting function pointer instead of std::function.
#define DECLARE_SUB_HANDLER(TYPE_NAME) void (*TYPE_NAME##Handler)(DATA(TYPE_NAME) *) = nullptr;

#define SUB_HANDLER(TYPE_NAME) TYPE_NAME##Handler

#define REGISTER_CUSTOM_CALLBACK(TYPE_NAME, CALLBACK) Sub##TYPE_NAME##Callback = CALLBACK;

#define GET_IMAGE_FAILSAFE_SWITCH(NAME, SWITCH)                                                  \
    do {                                                                                         \
        char *NAME##_switch = std::getenv("IMAGE_FAILSAFE_SWITCH_" #NAME);                       \
        if (!NAME##_switch) {                                                                    \
            MFF_LOG_INFO("Can't get IMAGE_FAILSAFE_SWITCH_" #NAME ", use default config: %d!",   \
                         CameraStatus::image_failsafe_switch.SWITCH);                            \
        } else {                                                                                 \
            if (std::string(NAME##_switch) == "ON") {                                            \
                CameraStatus::image_failsafe_switch.SWITCH = true;                               \
                MFF_LOG_INFO("Get IMAGE_FAILSAFE_SWITCH_" #NAME ": ON!");                        \
            } else if (std::string(NAME##_switch) == "OFF") {                                    \
                CameraStatus::image_failsafe_switch.SWITCH = false;                              \
                MFF_LOG_INFO("Get IMAGE_FAILSAFE_SWITCH_" #NAME ": OFF!");                       \
            } else {                                                                             \
                MFF_LOG_INFO("Get IMAGE_FAILSAFE_SWITCH_" #NAME ": %s, use default config: %d!", \
                             NAME##_switch, CameraStatus::image_failsafe_switch.SWITCH);         \
            }                                                                                    \
        }                                                                                        \
    } while (false)

#define FUNCTION_COSTTIME_MONITOR(FUNCTION)                                                     \
        double start_timestamp = MTIME()->timestamp().ms();                                     \
        FUNCTION;                                                                               \
        double cost_timestamp = MTIME()->timestamp().ms() - start_timestamp;                    \
        MFF_LOG_IF(ERROR,  cost_timestamp >= 300,                                               \
        "Process " STR(FUNCTION) " function cost time is long: %f.", cost_timestamp);      

#define MFF_FOR_START { uint64_t mff_loop_count = 0; for

#define MFF_FOR_END mff_loop_count++; if(mff_loop_count > 100000){MFF_LOG_ERROR("%s. loop times overlimit. end loop!!!", __FUNCTION__); break;}}

