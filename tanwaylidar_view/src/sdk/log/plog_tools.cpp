#include "./plog_tools.h"



plog::Severity getLogLevelFromEnv(std::string level)
{
    // const char *logLevelEnv = std::getenv("PLOG_LOG_LEVEL");
    // if (logLevelEnv)
    // {
    //     printf("get log level %s \n",logLevelEnv);
    //     std::string logLevel(logLevelEnv);
    if (level == "VERBOSE")
        return plog::verbose;
    if (level == "DEBUG")
        return plog::debug;
    if (level == "INFO")
        return plog::info;
    if (level == "WARNING")
        return plog::warning;
    if (level == "ERROR")
        return plog::error;
    if (level == "FATAL")
        return plog::fatal;
    if (level == "OFF")
        return plog::none;
    // }
    return plog::info; // 默认日志等级
}

