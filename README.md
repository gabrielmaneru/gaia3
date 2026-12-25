<div align="center">

# gaia3

**A C++20 game engine with an OpenGL PBR renderer, a level editor, a model editor and rigid body physics.**

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![OpenGL 4.6](https://img.shields.io/badge/OpenGL-4.6%20core-5586A4?logo=opengl&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.24%2B-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Windows-0078D6)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

</div>

## Contents

- [The engine](#the-engine)
- [Samples, labs and tools](#samples-labs-and-tools)
- [Getting started](#getting-started)
- [Using the level editor](#using-the-level-editor)
- [Writing an app](#writing-an-app)
- [Project layout](#project-layout)
- [Limits](#limits)
- [Dependencies](#dependencies)
- [License](#license)

## The engine

**Scene**
- Levels of entities and components, saved as JSON
- Reflection that saves a component's properties and shows them in the Inspector
- Typed events between entities and components

**Rendering**
- OpenGL 4.6 with metallic-roughness PBR, normal maps, emissive and cut-out materials, and tone mapping
- Directional and point lights, with a shadow map for the sun
- Frustum culling through a bounding volume hierarchy
- Skinned models, posed by an animation clip or by physics

**Assets**
- OBJ and binary FBX models, read and written, with skins and animation clips for FBX
- `.mtl` materials, `.glsl` shaders, and BMP, PNG, JPEG and TGA textures
- Resources found by name, where an app's replace the engine's

**Physics**
- Static, kinematic and dynamic bodies, stepped at a fixed rate and drawn smoothly at any frame rate
- Sphere, box, capsule and cylinder colliders, compounds of several solids, and triangle meshes for what never moves
- Contacts of up to four points: the separating axis theorem between boxes, and GJK with EPA for other solids
- A sequential impulse solver with friction, rolling friction and bounces
- Ball, hinge and spring joints between bodies or to the world, with limits, friction and motors
- Ragdolls that move the bones of their model
- Bodies at rest sleep until something wakes them
- Raycasts and overlaps, and what each collider resolves, detects or ignores by type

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
| **Geometry Lab**, in `labs/` | The geometry library, one scene per topic |
| **Physics Lab**, in `labs/` | How the physics works, one scene per topic |
| **Animation Lab**, in `labs/` | How models are animated, one scene per topic |
| **Model Editor**, in `tools/` | Builds and edits models: polygons, materials, bones, weights, animation and colliders. See its [guide](tools/modelEditor/README.md) |

### The labs

A **lab** shows one part of the engine, one interactive scene at a time.

| Geometry Lab | What it shows |
|---|---|
| Shapes | What each shape becomes when it is turned and stretched |
| Closest points | The nearest point of a shape to another |
| Overlap | Whether two shapes touch, and which side of a plane or a frustum one is on |
| Raycast | Where a ray hits a shape or a model |
| Bounding volumes | Several ways to find a sphere or a box around some points |
| Bounding volume hierarchy | How the trees split what they hold, and how little a query visits |
| Frustum culling | What the renderer draws, and what it leaves out |

| Physics Lab | What it shows |
|---|---|
| Contacts | Where two shapes touch, how deep and in which direction |
| Separating axes (SAT) | The ways that two boxes can touch, and the search for the direction between them |
| Minkowski (GJK and EPA) | The same for any two solids, step by step |
| Terrain | Bodies that roll down a mesh of hills |
| Contacts in a world | Many bodies, and how the pairs near each other are found |
| Sensors | A scanner made of rays, a zone that detects what enters it, and an overlap with a sphere |
| Solver | Stacks, piles, bounces, friction, rolling friction, compounds and locked rotation |
| Joints | Pendulums, chains, a door with a motor, springs, a crane, ragdolls and sleeping |

| Animation Lab | What it shows |
|---|---|
| Clips | The humanoid playing its clips over a floor that moves at their speed, with its bones in the details |
| Crossfade | Two humanoids changing between the same clips, one with a fade and one without, also in the middle of a fade |
| Locomotion | A humanoid that stands, walks, jogs and runs by the speed of the floor, with its feet in step or not, and ten of them side by side at different speeds |
| Layers | A humanoid that waves while it stands, walks or runs, from the bone that is clicked |
| State machine | A humanoid that stands, walks, runs, stops and jumps, with the states that choose its clips at the bottom of the view |

Every scene moves by itself, and **Animate** stops the ones with shapes to move. Click a shape to move it with the gizmo, or a body to push it in the scenes that have them. Its settings are in the **Scene** window, where **Details** adds the numbers behind it. The **Scenes** window lists the scenes, with an arrow on those that have several setups. **Reload** opens the current one again, with the settings it starts with.

| Key | Action |
|---|---|
| Right drag, middle drag, wheel | Orbit, pan and zoom |
| Left and right arrows | Previous and next setup |
| `Q`, `W`, `E`, `R` | Hide the gizmo, move, rotate and scale |
| `F5` | Start again |
| `V` | Wireframe or models, in the scenes that have models |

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
./out/build/x64-Debug/labs/animationLab/animationLab.exe
```

```bash
./out/build/x64-Debug/tools/modelEditor/modelEditor.exe
```

| App | Argument | Effect |
|---|---|---|
| All | `-frames N` | Closes after `N` frames |
| Labs | `-scene N` | Opens that scene first, counting from 0 |
| Labs | `-setup N` | Opens that setup of the scene, counting from 0 |
| Labs | `-all` | Shows every setup for a moment, and closes |
| Sandbox | `-level name` | Opens that level first |
| Sandbox | `-no_editor` | Runs the game alone |
| Sandbox | `-no_dock` | Floats the editor's windows over the game |

The Model Editor's are in its [guide](tools/modelEditor/README.md).

### Test

```bash
ctest --test-dir out/build/x64-Debug
```

There are over 1500 tests. Some open the apps for a few frames, so they need a GPU.

## Using the level editor

Hold the **right mouse button** in the Viewport to look around, with `W` `A` `S` `D` to move, `E` and `Q` to go up and down, and `Left Shift` to go faster.

| Where | What you can do |
|---|---|
| **Viewport** | Click an entity to select it. Play, Pause and Step are at the top |
| **Hierarchy**, right click | Create, rename, clone or delete entities, or drop one to the surface below |
| **Inspector** | Edit the selected entity. Right click to add or remove components |
| **Level** menu | New, Open, Save and Save As |
| **Gizmo** menu | Move, turn or scale the selected entity, along the world's axes or its own |
| **Physics** menu | Show colliders, contacts, the islands of bodies that touch and the broad phase's trees. The selected entity's collider always shows while the game isn't playing |
| **Settings** menu | Draw modes, culling, shadows and camera speed |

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

The two paths are defined in the app's [`CMakeLists.txt`](samples/sandbox/CMakeLists.txt).

A component declares its type and lists its properties, which are then saved with the level and shown in the Inspector:

```cpp
#include <app/scene/componentFactory.h>

class HealthComponent : public Component
{
	RTTI_DECLARE_COMP( HealthComponent, Component )
public:
	void Update( float deltaTime ) override;

private:
	float m_Health = 100.0f;
};
```

```cpp
RTTI_DEFINE_COMP( HealthComponent,
                  RTTI_PROPERTY( m_Health ) )

void HealthComponent::Update( float deltaTime )
{
}
```

## Project layout

```text
gaia3/
├── gaia3/              The engine, a static library, and its common assets
├── gaia3_tests/        Its tests
├── samples/sandbox/    Sample app
├── labs/               Geometry, Physics and Animation Labs, with what they share in _common
└── tools/modelEditor/  Model Editor, and its tests
```

The engine's own folders are in its [guide](gaia3/README.md#folders).

## Limits

- **Physics:** joints between different entities are only made from code, a fast body that also spins can pass through a thin one, and stacks of about 25 boxes can fall over
- **Lighting:** up to 8 lights, shadows from one directional light, and the same ambient light everywhere
- **Materials:** opaque or cut-out, nothing is see-through
- **Animation:** clips are blended by one value, such as the speed, so there is no walking sideways. There is one layer over them. State machines are written by hand, and the feet don't adapt to the ground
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
| [JsonCpp](https://github.com/open-source-parsers/jsoncpp) | Saving levels and colliders |
| [spdlog](https://github.com/gabime/spdlog) | Logging |
| [stb_image](https://github.com/nothings/stb) | Reading textures |
| [GoogleTest](https://github.com/google/googletest) | Tests |

## License

gaia3 is released under the [MIT License](LICENSE.md). What others made keeps its own terms:

- The libraries above
- The editor's font, [Cascadia Mono](https://github.com/microsoft/cascadia-code), under the [SIL Open Font License](gaia3/assets/fonts/LICENSE_OFL.txt)
- The [labs' models](labs/_common/assets/README.md). The Stanford bunny and dragon can't be used commercially without Stanford's permission
