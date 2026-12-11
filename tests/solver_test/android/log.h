#ifndef STUB_ANDROID_LOG_H
#define STUB_ANDROID_LOG_H
#include <cstdio>
#define ANDROID_LOG_INFO 4
#define ANDROID_LOG_WARN 5
#define ANDROID_LOG_ERROR 6
#define ANDROID_LOG_DEBUG 3
inline int __android_log_print(int, const char*, const char* fmt, ...) { (void)fmt; return 0; }
#endif
