#pragma once
#include "mlog_core/mlog.h"

#define MLOG_CALM_DOWN(LEVEL, ...) /* this is used to prevent prematured eval of __VA_ARGS__*/      \
    do {                                                                                            \
        if(mlog_sedative::Endpoint::get()->get_local_settings().level <= mlog::MLOG_LEVEL_##LEVEL)  \
            mlog_sedative::Endpoint::get()->record_log(mlog::MLOG_LEVEL_##LEVEL, __VA_ARGS__);      \
    } while (false);

#define SYS_LOG_INIT(SETTING_PTR)                   \
    do {                                            \
        mlog_sedative::Endpoint::init(SETTING_PTR); \
    } while (false);

#ifdef __GNUC__
    void log_check_args(const char *format, ...) __attribute__ ((format (printf, 1, 2)));
#else
    void log_check_args(const char *format, ...);
#endif

#define SYS_LOG(LEVEL, ...)                    \
    do {                                       \
        if (false){                            \
            log_check_args(__VA_ARGS__);       \
        }                                      \
        MLOG_CALM_DOWN(LEVEL, __VA_ARGS__)     \
    } while (false);

#define SYS_LOG_IF(LEVEL, COND, ...)           \
    do {                                       \
        if (COND){                             \
            SYS_LOG(LEVEL, __VA_ARGS__);       \
        }                                      \
    } while (false);

#define SYS_LOG_LEVEL_SET(LEVEL)

#define MFF_LOG_INIT(SETTING_PTR) SYS_LOG_INIT(SETTING_PTR)
#define MFF_LOG(LEVEL, ...) SYS_LOG(LEVEL, __VA_ARGS__)
#define MFF_LOG_DEBUG(...) SYS_LOG(DEBUG, __VA_ARGS__)
#define MFF_LOG_INFO(...) SYS_LOG(INFO, __VA_ARGS__)
#define MFF_LOG_WARN(...) SYS_LOG(WARN, __VA_ARGS__)
#define MFF_LOG_ERROR(...) SYS_LOG(ERROR, __VA_ARGS__)
#define MFF_LOG_IF(LEVEL, COND, ...) SYS_LOG_IF(LEVEL, COND, __VA_ARGS__)
#define MFF_LOG_LEVEL_SET(LEVEL) SYS_LOG_LEVEL_SET(LEVEL)

#define FUNCTION_COSTTIME_MONITOR(FUNCTION)                                                     \
        double start_timestamp = MTIME()->timestamp().ms();                            \
        FUNCTION;                                                                               \
        double cost_timestamp = MTIME()->timestamp().ms() - start_timestamp;           \
        MFF_LOG_IF(ERROR,  cost_timestamp >= 300,                                               \
        "Process " STR(FUNCTION) " function cost time is long: %f.", cost_timestamp);

#define MFF_FOR_START { uint64_t mff_loop_count = 0; for

#define MFF_FOR_END mff_loop_count++; if(mff_loop_count > 100000){MFF_LOG_ERROR("%s. loop times overlimit. end loop!!!", __FUNCTION__); break;}}


namespace mlog_sedative {
struct Endpoint {
    /* im here utill mlog is ready to reveal instance's setting */
    static mlog::MLogSettings* setting_init(mlog::MLogSettings* setting);
    static std::shared_ptr<mlog::MLogManager> init(mlog::MLogSettings* setting);
    static std::shared_ptr<mlog::MLogManager> get();
};

}  // namespace mlog_sedative