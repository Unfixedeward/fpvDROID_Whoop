/* libusb's config.h for MinGW: what its msvc/config.h has, without what only Microsoft's compiler takes. */
#pragma once
#define DEFAULT_VISIBILITY
#define ENABLE_LOGGING 1
#define PLATFORM_WINDOWS 1
#define PRINTF_FORMAT(a, b)
/* (windows.h does not, with NOMINMAX) */
#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
