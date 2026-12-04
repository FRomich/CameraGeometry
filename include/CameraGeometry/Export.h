
#pragma once

#ifdef _WIN32

#ifdef CAMERAGEOMETRY_EXPORTS
#define CAMERAGEOMETRY_API __declspec(dllexport)
#else
#define CAMERAGEOMETRY_API __declspec(dllimport)
#endif

#else

#define CAMERAGEOMETRY_API

#endif
