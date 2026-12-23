<div align="center">

# gaia3

**A C++20 game engine with an OpenGL PBR renderer, a level editor, a model editor and rigid body physics.**

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![OpenGL 4.6](https://img.shields.io/badge/OpenGL-4.6%20core-5586A4?logo=opengl&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.24%2B-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Windows-0078D6)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

</div>

> [!NOTE]
> gaia3 is in early development. See [Current limits](#current-limits).

## Contents

- [The engine](#the-engine)
- [Samples, labs and tools](#samples-labs-and-tools)
- [Getting started](#getting-started)
- [Using the level editor](#using-the-level-editor)
- [Writing an app](#writing-an-app)
- [Project layout](#project-layout)
- [Current limits](#current-limits)
- [Dependencies](#dependencies)
- [License](#license)

## The engine

**Scene**
- Levels of entities and components, saved as JSON
- Reflection that saves a component's properties and shows them in the Inspector
- Typed events between entities and components

**Rendering**
- OpenGL 4.6 with metallic-roughness PBR, normal maps and tone mapping
- Directional and point lights, with a shadow map for the sun
- Frustum culling through a bounding volume hierarchy
- Skeletal animation on the GPU

**Assets**
- OBJ and binary FBX models, read and written, with skins and animation clips for FBX
- `.mtl` materials, `.glsl` shaders, and BMP, PNG, JPEG and TGA textures
- Resources found by name, where an app's replace the engine's

**Physics**
- Static, kinematic and dynamic rigid bodies, stepped at a fixed rate and drawn smoothly at any frame rate
- Sphere, box, capsule and triangle mesh colliders, with flags for what touches what
- Contacts with up to four points, by the separating axis theorem and closest points
- A sequential impulse solver with friction and bounces, which keeps stacks standing
- Ball, hinge and spring joints between two bodies or to the world, with limits, friction and motors
- Raycasts, shape casts and overlaps, and what each collider resolves, detects or ignores by type

**Geometry and math**
- Vectors, matrices, quaternions and transforms
- Closest points, overlaps and raycasts between shapes
- Bounding volumes, and static and dynamic bounding volume hierarchies

**Level editor**
- Docked or floating layout with Hierarchy, Viewport and Inspector
- Gizmos, pixel-perfect picking and debug drawing, also of the physics
- Play, Pause and Step, where Stop puts the level back as it was

The details are in the [engine guide](gaia3/README.md).

## Samples, labs and tools

| App | What it is |
|---|---|
| **Sandbox**, in `samples/` | The level editor on a small level. The reference for using the engine |
| **Geometry Lab**, in `labs/` | The geometry library: shapes, closest points, overlaps, raycasts, bounding volumes, hierarchies and culling |
| **Physics Lab**, in `labs/` | How contacts are found: two shapes, the separating axis theorem step by step, a shape on a mesh, and many bodies. Then the solver, with stacks, piles and a slope, where a click pushes a body and those at rest sleep, joints with chains, a door, a ragdoll that moves the bones of its model, and springs, and queries and detection |
| **Model Editor**, in `tools/` | Builds and edits models: polygons, materials, bones, weights and animation. See its [guide](tools/modelEditor/README.md) |

A **lab** shows one part of the engine, one interactive scene at a time. Click a shape to move it with the gizmo, and read the results in the **Scene** window. The left and right arrows change the scene, and the **Help** menu has the rest. The Physics Lab's scenes with many bodies are in wireframe, and **V** shows their models instead.

## Getting started

### Requirements

| Tool | Notes |
|---|---|
| [MSYS2](https://www.msys2.org/) UCRT64 | GCC toolchain, with `C:\msys64\ucrt64\bin` on your `PATH` |
| [CMake](https://cmake.org/) 3.24+ | |
| [vcpkg](https://vcpkg.io/) | Expected at `C:/vcpkg`. Dependencies install on the first configure |

### Build

In Visual Studio, open the folder, pick `x64-Debug` or `x64-Release` and build. From the command line:

```bash
cmake -S . -B out/build/x64-Debug -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-mingw-dynamic -DVCPKG_HOST_TRIPLET=x64-mingw-dynamic
```

```bash
cmake --build out/build/x64-Debug
```

| Option | Effect |
|---|---|
| `-DGAIA3_BUILD_TESTS=OFF` | Leaves out the tests |
| `-DGAIA3_BUILD_SAMPLES=OFF` | Leaves out the samples, labs and tools |
| `-DGAIA3_USE_PCH=OFF` | No precompiled header, to check that each file includes what it uses |

### Run

```bash
./out/build/x64-Debug/samples/sandbox/sandbox.exe
```

```bash
./out/build/x64-Debug/labs/geometryLab/geometryLab.exe
```

```bash
./out/build/x64-Debug/labs/physicsLab/physicsLab.exe
```

```bash
./out/build/x64-Debug/tools/modelEditor/modelEditor.exe
```

All of them take `-frames N`, which closes them after `N` frames. The sandbox also takes:

| Argument | Effect |
|---|---|
| `-no_editor` | Runs the game alone |
| `-no_dock` | Floats the editor's windows over the game |
| `-level name` | Opens that level at startup |

### Test

```bash
ctest --test-dir out/build/x64-Debug
```

Over 1000 tests. Some open each app for a few frames, so they need a GPU.

## Using the level editor

Hold the **right mouse button** in the Viewport to look around, with `W` `A` `S` `D` to move, `E` and `Q` to go up and down, and `Left Shift` to go faster.

| Where | What you can do |
|---|---|
| **Viewport** | Click an entity to select it, then move, turn or scale it with the gizmo. Play, Pause and Step are at the top |
| **Hierarchy**, right click | Create, rename, clone or delete entities, or drop one to the surface below |
| **Inspector** | Edit the selected entity. Right click to add or remove components |
| **Level** menu | New, Open, Save and Save As |
| **Physics** menu | Show colliders, where they touch and the broad phase's trees. The selected entity's collider always shows while the game isn't playing |
| **Settings** menu | Draw modes, shadows, culling and camera speed |

## Writing an app

An app fills in an `AppConfig` and hands control to the engine. The sandbox's [`main.cpp`](samples/sandbox/src/main.cpp) is the full version of this one:

```cpp
#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/modelComponent.h>

int main()
{
	AppConfig config;
	config.canvas         = { 2560, 1440 };
	config.title          = "My app";
	config.appPath        = PROJECT_ASSETS_PATH;
	config.commonPath     = GAIA3_ASSETS_PATH;
	config.editor.enabled = true;

	if( !App::Init( config ) )
		return 1;

	Level* level = App::GetSession().GetCurrentLevel();

	Entity* camera = level->CreateEntity( "Camera" );
	camera->SetPosition( Vec3( 0.0f, 0.0f, 5.0f ) );
	camera->AddComponent<FreeCameraComponent>();

	Entity* cube = level->CreateEntity( "Cube" );
	cube->AddComponent<ModelComponent>()->SetModel( "cube" );

	App::Run();
	App::Shutdown();
	return 0;
}
```

A component declares its type and lists its properties, which are then saved with the level and shown in the Inspector:

```cpp
class HealthComponent : public Component
{
	RTTI_DECLARE_COMP( HealthComponent, Component )
public:
	void Update( float deltaTime ) override;

private:
	float m_Health = 100.0f;
};

RTTI_DEFINE_COMP( HealthComponent,
                  RTTI_PROPERTY( m_Health ) )
```

## Project layout

```text
gaia3/
├── gaia3/              The engine, a static library, and its common assets
├── gaia3_tests/        Its tests
├── samples/sandbox/    Sample app
├── labs/               Geometry Lab and Physics Lab, with what they share in _common
└── tools/modelEditor/  Model Editor
```

The engine's own folders are in its [guide](gaia3/README.md#folders).

## Current limits

- **Physics:** joints only from code, very fast bodies can pass through thin ones, and stacks of about 20 boxes fall over
- **Lighting:** up to 8 lights, shadows from one directional light, and no image-based lighting
- **Animation:** one clip at a time, without blending
- **Scene:** entities have no parents, and only one camera is used
- **Level editor:** no undo, and no warning about unsaved changes
- **Formats:** no glTF or text FBX
- **Platform:** built and tested only on Windows, with MinGW UCRT64

## Dependencies

Installed through vcpkg from [`vcpkg.json`](vcpkg.json):

| Library | Used for |
|---|---|
| [GLFW](https://www.glfw.org/) | Window and input |
| [glad](https://glad.dav1d.de/) | OpenGL loading |
| [Dear ImGui](https://github.com/ocornut/imgui) | Editor interface |
| [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo) | Viewport gizmos |
| [JsonCpp](https://github.com/open-source-parsers/jsoncpp) | Saving levels |
| [spdlog](https://github.com/gabime/spdlog) | Logging |
| [stb_image](https://github.com/nothings/stb) | Reading textures |
| [GoogleTest](https://github.com/google/googletest) | Tests |

## License

gaia3 is released under the [MIT License](LICENSE.md). What others made keeps its own terms:

- The libraries above
- The editor's font, [Cascadia Mono](https://github.com/microsoft/cascadia-code), under the [SIL Open Font License](gaia3/assets/fonts/LICENSE_OFL.txt)
- The [labs' models](labs/_common/assets/models/README.md). The Stanford bunny and dragon can't be used commercially without Stanford's permission
