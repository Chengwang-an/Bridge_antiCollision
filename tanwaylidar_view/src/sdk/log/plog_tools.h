#pragma once

#include <iostream>
#include <plog/Log.h>
#include <plog/Init.h>
#include <plog/Appenders/RollingFileAppender.h>
#include <plog/Formatters/TxtFormatter.h>

#define ANSI_COLOR_RED "\x1b[31m"
#define ANSI_COLOR_YELLOW "\x1b[33m"
#define ANSI_COLOR_RESET "\x1b[0m"
#define TW_INFO std::cout << ANSI_COLOR_YELLOW << "[INFO] " << ANSI_COLOR_RESET
#define TW_ERROR std::cerr << ANSI_COLOR_RED << "[ERROR] " << ANSI_COLOR_RESET

plog::Severity getLogLevelFromEnv(std::string level);
