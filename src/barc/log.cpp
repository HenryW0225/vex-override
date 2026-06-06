#include "barc/log.hpp"
#include <cstdio>
#include <stdarg.h>

barc::LogLevel barc::currentLevel = NOTHING;

void barc::logMessage(barc::LogLevel level, const char *format, ...) {
  if (currentLevel < level)
    return;

  va_list args;
  va_start(args, format);
  vprintf(format, args);
  va_end(args);
}