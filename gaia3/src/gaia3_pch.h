#pragma once

// Measured on 2026-11-29 with GCC 16.2 as a clean x64-Debug build of the gaia3 library, 49 .cpp files:
// no PCH 80s, core/log.h alone 46s, core/log.h and json/json.h 44s
//
// Added:
// - core/log.h: brings spdlog and fmt into 37 of the 49 files, about 0.75s each to parse, saves 34s.
//   Through core/log.h rather than spdlog directly, as its Debug <intrin.h> keeps stb_image's SSE code in
//   texture.cpp compiling with a PCH
// - json/json.h: reached by 28 files through core/serializationTypes.h, saves 2s
//
// Tried and left out:
// - <memory>, <string>, <vector>, <unordered_map>, <functional>, <sstream>: no change, spdlog already brings them
// - glad/glad.h, imgui.h, <algorithm>, <filesystem>: 2s slower, only 5 to 15 files use them and every file would
//   load them with the PCH
// - Engine headers like core/types.h and the math headers: cheap to parse, and editing one would rebuild the PCH
#include <core/log.h>
#include <json/json.h>
