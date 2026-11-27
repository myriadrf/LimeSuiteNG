/**
@file Logger.cpp
@author Lime Microsystems
@brief API for reporting error codes and error messages.
*/

#include "rang.hpp" // terminal colors

#include "limesuiteng/Logger.h"
#include "LoggerInternal.h"

#include <iostream>
#include <string>

#include "limesuiteng/ToString.h"

using namespace std::literals::string_literals;

namespace lime {

std::mutex Logger::handlerMutex;
LogHandler Logger::logHandler{ Logger::defaultLogHandler };
thread_local int Logger::_reportedErrorCode{ 0 };
thread_local std::string Logger::_reportedErrorMessage{ ""s };

void Logger::defaultLogHandler(const LogLevel level, const std::string& message)
{
    if (level > LogLevel::Warning)
        return;
    switch (level)
    {
    case LogLevel::Critical:
    case LogLevel::Error:
        std::cerr << rang::fg::red << message << rang::fg::reset << std::endl;
        break;
    case LogLevel::Warning:
        std::cerr << rang::fg::yellow << message << rang::fg::reset << std::endl;
        break;
    case LogLevel::Info:
        std::cerr << rang::fg::green << message << rang::fg::reset << std::endl;
        break;
    case LogLevel::Verbose:
        std::cerr << message << rang::fg::reset << std::endl;
        break;
    case LogLevel::Debug:
        std::cerr << rang::fg::gray << message << rang::fg::reset << std::endl;
        break;
    default:
        std::cerr << message << std::endl;
    }
}

void Logger::logHandlerWrapper(const LogLevel level, const std::string& message)
{
    LogHandlerCString handler;
    {
        const std::lock_guard<std::mutex> lock(handlerMutex);
        handler = logHandlerCString;
    }
    handler(level, message.c_str());
}

void registerLogHandler(const LogHandler handler)
{
    const std::lock_guard<std::mutex> lock(Logger::handlerMutex);
    Logger::logHandler = handler ? handler : Logger::defaultLogHandler;
    Logger::logHandlerCString = handler ? Logger::logHandlerCStringWrapper : Logger::defaultLogHandlerCString;
}

const std::string& GetLastErrorMessage(void)
{
    return Logger::_reportedErrorMessage;
}

void critical(const std::string& text)
{
    log(LogLevel::Critical, text);
}

int error(const std::string& text)
{
    log(LogLevel::Error, text);
    return -1;
}

void warning(const std::string& text)
{
    log(LogLevel::Warning, text);
}

void info(const std::string& text)
{
    log(LogLevel::Info, text);
}

void debug(const std::string& text)
{
    log(LogLevel::Debug, text);
}

void log(const LogLevel level, const std::string& text)
{
    LogHandler handler;
    {
        const std::lock_guard<std::mutex> lock(Logger::handlerMutex);
        handler = Logger::logHandler;
    }
    handler(level, text);
}

OpStatus ReportError(const OpStatus errnum)
{
    return ReportError(errnum, ToString(errnum));
}

template<class T> T ReportErrorTemplate(const T errnum, const std::string& text)
{
    Logger::_reportedErrorMessage = text;
    log(LogLevel::Error, text);
    return errnum;
}

int ReportError(const int errnum, const std::string& text)
{
    return ReportErrorTemplate(errnum, text);
}

OpStatus ReportError(const OpStatus errnum, const std::string& text)
{
    return ReportErrorTemplate(errnum, text);
}

} // namespace lime
