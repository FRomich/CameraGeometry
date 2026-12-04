
#pragma once

#if defined(_WIN32) || defined(__CYGWIN__)
#if defined(CAMERAGEOMETRY_EXPORTS)
#define CAMERAGEOMETRY_API __declspec(dllexport)
#else
#define CAMERAGEOMETRY_API __declspec(dllimport)
#endif
#else
#if defined(CAMERAGEOMETRY_EXPORTS)
#define CAMERAGEOMETRY_API __attribute__((visibility("default")))
#else
#define CAMERAGEOMETRY_API
#endif
#endif
