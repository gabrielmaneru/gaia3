#pragma once

// Measured on 2026-12-23 with GCC 16.2, as a clean Debug build of the engine library with 129 .cpp files on 14 threads. Two runs of the
// same case can differ by up to 3s:
// no PCH 26s, only json/json.h 21s, only core/system/log.h 21s, both 20s
//
// Added:
// - core/system/log.h: brings <format> into every file that logs. In Debug it also includes <intrin.h>, which stb_image's SSE code in
//   texture.cpp needs to compile with a PCH
// - json/json.h: most files include it through core/system/serializationTypes.h
//
// Tried and left out:
// - <format> instead of core/system/log.h: 22s
// - spdlog/spdlog.h: 25s, as only log.cpp uses it. Also, texture.cpp doesn't compile with it
// - <memory>, <string>, <vector>, <unordered_map>, <functional>, <sstream>, <algorithm>: 1s faster at most, less than two runs can differ
// - <filesystem>: no change
// - Engine headers like core/system/types.h and the math ones: they are fast to parse, and editing one would build the PCH again
#include <core/system/log.h>
#include <json/json.h>
