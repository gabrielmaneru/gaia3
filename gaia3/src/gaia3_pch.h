#pragma once

// Measured on 2026-12-23 with GCC 16.2 as a clean Debug build of the engine library, 129 .cpp files on 14 threads. Runs of the same one
// differ by up to 3s:
// no PCH 26s, json/json.h alone 21s, core/system/log.h alone 21s, both 20s
//
// Added:
// - core/system/log.h: brings <format> into every file that logs. Its Debug <intrin.h> also keeps stb_image's SSE code in texture.cpp
//   compiling with a PCH
// - json/json.h: reached by most files through core/system/serializationTypes.h
//
// Tried and left out:
// - <format> instead of core/system/log.h: 22s
// - spdlog/spdlog.h: 25s, as only log.cpp uses it, and texture.cpp doesn't compile with it
// - <memory>, <string>, <vector>, <unordered_map>, <functional>, <sstream>, <algorithm>: 1s faster at most, within what runs differ
// - <filesystem>: no change
// - Engine headers like core/system/types.h and the math headers: cheap to parse, and editing one would rebuild the PCH
#include <core/system/log.h>
#include <json/json.h>
