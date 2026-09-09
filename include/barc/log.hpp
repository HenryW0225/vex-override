#pragma once

namespace barc {

enum LogLevel { NOTHING = 0, INFO, DEBUG, TELEMETRY, TRACE };

void logMessage(LogLevel level, const char *format, ...);

extern LogLevel currentLevel;

} // namespace barc
