#include "common/log.h"

#include <windows.h>

#include <cctype>
#include <cstdarg>
#include <cstdio>

namespace bambu6dof {

namespace {

LogLevel ParseLevel(const std::string& s) {
  std::string low;
  for (char c : s) {
    low.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  if (low == "debug" || low == "dbg") return LogLevel::Debug;
  if (low == "warn" || low == "warning") return LogLevel::Warn;
  if (low == "error" || low == "err") return LogLevel::Error;
  return LogLevel::Info;
}

const char* LevelTag(LogLevel level) {
  switch (level) {
    case LogLevel::Debug: return "DBG";
    case LogLevel::Info: return "INF";
    case LogLevel::Warn: return "WRN";
    case LogLevel::Error: return "ERR";
  }
  return "INF";
}

}  // namespace

Logger& Logger::Get() {
  static Logger instance;
  return instance;
}

bool Logger::Open(const std::wstring& path, const std::string& level) {
  std::lock_guard<std::mutex> lock(mutex_);
  minLevel_ = ParseLevel(level);
  if (file_) {
    std::fclose(static_cast<FILE*>(file_));
    file_ = nullptr;
  }
  FILE* f = _wfopen(path.c_str(), L"a");
  if (!f) {
    return false;
  }
  file_ = f;
  return true;
}

void Logger::SetLevel(const std::string& level) {
  std::lock_guard<std::mutex> lock(mutex_);
  minLevel_ = ParseLevel(level);
}

void Logger::Close() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (file_) {
    std::fflush(static_cast<FILE*>(file_));
    std::fclose(static_cast<FILE*>(file_));
    file_ = nullptr;
  }
}

void Logger::Write(LogLevel level, const char* fmt, ...) {
  if (static_cast<int>(level) < static_cast<int>(minLevel_)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!file_) {
    return;
  }
  SYSTEMTIME st{};
  GetLocalTime(&st);
  FILE* f = static_cast<FILE*>(file_);
  std::fprintf(f, "%04u-%02u-%02u %02u:%02u:%02u.%03u [%s] [%lu] ",
               st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond,
               st.wMilliseconds, LevelTag(level),
               static_cast<unsigned long>(GetCurrentThreadId()));
  va_list args;
  va_start(args, fmt);
  std::vfprintf(f, fmt, args);
  va_end(args);
  std::fputc('\n', f);
  std::fflush(f);
}

}  // namespace bambu6dof
