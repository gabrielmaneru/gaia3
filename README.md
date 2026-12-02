<div align="center">

# gaia3

**A C++20 game engine with an entity-component scene, an OpenGL renderer and a built-in level editor.**

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![OpenGL 4.6](https://img.shields.io/badge/OpenGL-4.6%20core-5586A4?logo=opengl&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.24%2B-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Windows-0078D6)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

</div>

> [!NOTE]
> gaia3 is in early development. It can author, save and reload levels, and draws models with PBR materials, textures and normal maps lit by directional and point lights, with a shadow map for the sun. See [Current limits](#current-limits).

## Contents

- [Features](#features)
- [Getting started](#getting-started)
- [Using the editor](#using-the-editor)
- [Writing an app](#writing-an-app)
- [How it fits together](#how-it-fits-together)
- [Project layout](#project-layout)
- [Current limits](#current-limits)
- [Dependencies](#dependencies)
- [License](#license)

## Features

**Scene**
- Levels made of entities and components, with one component of each type per entity
- Save and load levels as JSON, including entity clones and resource references
- Components register themselves and can be added by name

**Reflection**
- Custom RTTI with property lists that drive both serialization and the Inspector
- Components get a working Inspector for free, and can override it with their own

**Resources**
- Every resource type has its own folder: `levels/`, `models/`, `materials/`, `shaders/` and `textures/`
- Resources are found by short name, so `models/cube.obj` is simply `cube`
- Built-in shapes, one unit across: `cube`, `tetrahedron`, `octahedron`, `icosahedron`, `dodecahedron`, a `plane` facing up (+Y), and a `quad` and `triangle` facing +Z, the side a camera sees from its starting direction, like glTF models
- App assets override the engine's common assets
- Typed references (`ResourceRef<Model>`) that save as names and pick from a dropdown in the Inspector

**Rendering**
- OpenGL 4.6 core renderer that draws into a framebuffer
- The driver's debug output goes to the log, each message once, from a debug context in Debug builds
- Wavefront `.obj` models, where each object or group becomes a mesh with one sub-mesh per material
- `ModelAsset` keeps a whole model for editing, whatever file it came from, with nothing of any file format in it: a `SkeletonData` of bones, each with a name, a parent and its place inside it, under a root matrix that turns the file's axes and units into the engine's; meshes, each on a bone and moving with it, with a skin of the bones that bend it; its materials and the `.mtl` libraries they are in; and an `AnimationLibrary` of clips keying the bones' positions, rotations and scales. A bone is a joint or a group, and keeps where it was when skins were bound to it. Every format reads into one and writes from one; an OBJ object becomes a mesh on a root bone of its own. Draw data has one mesh per mesh, so their indices match
- `FbxDocument` reads and writes binary FBX files (7.4, and the 64-bit 7.5 and later) as a tree of nodes, every value kept with its type, so writing gives back the same file. Arrays are inflated when read and compressed again when written, and the text form can be written for reading and comparing. `FbxFile` turns them into a `ModelAsset` and back. FBX's own terms, its transform parts, curve nodes and property names, stay in `gfx/model/utils` with the readers and writers
- `FbxFile` reads FBX models: every Model becomes a bone placed by its whole FBX transform (pre and post rotations and pivots included), LimbNodes as joints, a Mesh geometry becomes a mesh on its model's bone with its normals and UVs per vertex and its geometric transform baked in, and materials become the model's own, with their diffuse, transparency, emissive and normal textures found by file name. Values stay in the file's axes and units, the skeleton's root matrix turns them into the engine's Y up and metres. Skins become each mesh's weights, one list of bones per position, with the bones' bind matrices; the bind pose marks the bones bound and where; and animation stacks become clips with their layers. A bone whose transform is plain translation, rotation and scaling keeps its curves and every key as the file stores them, in its rotation order; one with pivots, offsets or pre and post rotations is baked into linear keys once a frame. Saving writes the whole file from the asset, laid out as the FBX SDK writes it so other tools read it: bones as Mesh, LimbNode or Null models with their plain transforms, meshes with indexed normals and UVs, materials and their textures, skins, the bind pose, every clip's keys as they are, the axes, units and frame rate. Rotations animated in another order than their bone's are sampled into it once a frame, and a library material is written by name, which the Model Editor fills in from its `.mtl` first
- `PolygonMesh` is one geometry as the file has it: shared positions and polygons with any number of vertices, cut into triangles only for drawing, with each polygon naming its material
- Skeletal animation on the GPU: a model with skins or clips is drawn with a palette of matrices, each vertex following up to four of them, weighed, in the default, shadow and pick shaders. Each skin bone gets one, and each mesh one for its vertices no bone moves, so meshes move with their bone too. `AnimationLibrary::Sample` puts every bone at its default, then evaluates a clip's curves at a time (constant, linear and cubic keys, with the file's slopes or slopes worked out from the keys around) into the bones' positions, rotations, as Euler angles in each channel's order, and scales; `Skeleton::Pose` then places them. `ModelComponent` plays a clip by name, looping or once, at any speed, and `Time::GetFrameTime` gives the seconds each frame takes (`Time` also counts frames, the frame rate and the time since start, and `Input` is reached the same way, through static calls like `Input::IsKeyDown`)
- Material libraries from `.mtl` files, each material with a colour, textures, a cut-out mask, a normal map, metallic-roughness PBR values or textures, a shader and an optional two-sided flag
- Metallic-roughness PBR lighting (GGX) in linear colour, tone mapped for the screen
- Shaders in `.glsl` files, with both stages in one file
- BMP, PNG, JPEG and TGA textures, with optional import settings for filtering, wrapping and mipmaps
- Texture formats and sampling described by `TextureProperties`, with presets shared by textures and render targets
- Missing materials and textures draw with a recognisable error texture
- One camera, with mouse look and WASD movement

**Editor**
- Docked layout with Hierarchy, Viewport and Inspector panels, built on ImGui
- Create, clone, rename and delete entities, and add or remove components
- Translate, rotate and scale gizmos in the Viewport, along the world's axes or the entity's own
- Debug shapes from anywhere for one frame: `debugDraw::DrawLine`, `DrawTriangle` and `DrawBox` (wire or solid), hidden behind surfaces or drawn on top, blended by their colour's alpha
- `Color` properties, like a light's, get a colour picker in the Inspector
- Unity and Unreal inspired theme that follows the Windows display scale
- Off by default, each app turns it on through `AppConfig`
- Built on `EditorShell`, which holds the ImGui setup, viewport, gizmo and Settings menu. `LevelEditor` adds the level tools and is the default, and an app can supply its own editor with `AppConfig::createEditor`

**Foundations**
- Math library: vectors, matrices, quaternions and transforms
- `Color` (red, green, blue and alpha) for lights, materials and debug shapes, saved as `r`, `g`, `b`, `a`
- Logging with a clear policy (see [Logging](#logging))
- A GoogleTest suite with over 400 tests

## Getting started

### Requirements

| Tool | Notes |
|---|---|
| [MSYS2](https://www.msys2.org/) UCRT64 | GCC toolchain, with `C:\msys64\ucrt64\bin` on your `PATH` |
| [CMake](https://cmake.org/) 3.24+ | Apps link the engine as a whole archive, so every resource type and component registers itself |
| [vcpkg](https://vcpkg.io/) | Expected at `C:/vcpkg`. Dependencies install automatically on the first configure |

### Visual Studio

Open the folder in Visual Studio. `CMakeSettings.json` provides the `x64-Debug` and `x64-Release` configurations, so pick one and build.

### Command line

```bash
cmake -S . -B out/build/x64-Debug -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-mingw-dynamic -DVCPKG_HOST_TRIPLET=x64-mingw-dynamic
```

```bash
cmake --build out/build/x64-Debug
```

Tests and samples can be switched off with `-DGAIA3_BUILD_TESTS=OFF` and `-DGAIA3_BUILD_SAMPLES=OFF`. `-DGAIA3_USE_PCH=OFF` builds the engine without its precompiled header, which checks that every file includes what it uses. CMake adds the precompiled header to engine files itself, so they don't include it.

### Run the sandbox

```bash
./out/build/x64-Debug/samples/sandbox/sandbox.exe
```

| Argument | Effect |
|---|---|
| `-no_editor` | Runs the game alone, full window |
| `-no_dock` | Uses the floating editor layout, currently only used for testing |
| `-frames N` | Closes after `N` frames |
| `-level name` | Opens that level at startup instead of the default one |

### Run the Model Editor

A second sample, an editor for one model at a time built on the same `EditorShell`. It works on a project's assets, the sandbox's by default.

```bash
./out/build/x64-Debug/samples/modelEditor/modelEditor.exe -model sponza
```

| Argument | Effect |
|---|---|
| `-project path` | Uses that assets folder as the project instead of the sandbox's |
| `-model name` | Opens that model of the project at startup |
| `-frames N` | Closes after `N` frames |

**File** opens the project's models or imports an `.obj` or `.fbx` from any path. **Save** (`Ctrl+S`) writes the model back to its file, and **Save As** to any path, as `.obj` or `.fbx` by its extension, warning when a file is already there. An FBX is written whole, with its bones, skins, bind pose, materials and clips, its pivots and pre-rotations baked into plain transforms and its library materials copied in; OBJ can't hold the hierarchy, bones or animation, so Save As `.obj` logs what it leaves out. The model's name shows a `*` while it has unsaved changes. Files are written exactly as they read back, numbers included, and materials stay in their `.mtl` files. The **Model** panel shows the model's hierarchy: each bone (an OBJ object's, or an FBX mesh, bone or group), a bone carrying a mesh shown as that mesh with its sub-meshes and materials, then its children, and outlines the selected one in the viewport. It has two sections: **Meshes**, and **Skeleton** when the model has bones, with a toolbar to turn the bone drawing on and off and to expand or collapse the whole list. Bones are labelled, skinned meshes say so, and selecting one opens its parents. The skeleton is drawn over the model by default with the engine's `bone` model, from each joint to its child joints, the selected bone in blue. A selected bone or group can be moved, turned and scaled with the gizmo or its Transform fields, which show its place inside its parent in the file's units, its children moving along. A bone the file bound a skin to is edited like in Blender's armature edit mode: its bind pose and the skin's bind matrices move with it, so the mesh stays where it is and is tied to the bone where it now is, and the animation then moves it from there. Its own transform follows when it matched the bind pose, otherwise it is the animation's rest and stays. While a clip is shown, moving a bone keys it instead, see the Timeline. Bones can be deleted, and added: **Add bone** in the Asset tab adds a root bone at the model's origin, and a bone's **Add child bone** carries on from it the way it points. New bones are named like Blender's, Bone, Bone.001 and on, and in a model with bound bones they are bound where they are added. With vertices selected in a model with bones, the Inspector's **Weights** section lists the bones moving them, each with its weight averaged over the selection: changing one sets it on every selected vertex, the other bones scaled to make up the rest like Blender's auto normalize, and `x` takes a bone off. **Assign to** gives them a bone at the **Weight** above it, adding the bone to the mesh's skin, or giving the mesh a skin, when needed, and **Normalize** makes each vertex's weights add up to 1. The Skeleton toolbar's **Weights** colours the skinned meshes by how much the last selected bone moves them, blue for none to red for all, at rest. Added bones are saved to FBX as bones, with a skeleton attribute and their bind pose. The Inspector shows whether a bone is a joint or a group, a mesh's skin, how many vertices a bone moves and a selected vertex's weights; the Asset tab lists the skins and the animation clips with their length. The **Timeline**, along the bottom under the Viewport, its **Statistics** and the Inspector, plays and keys them: pick a clip, then **Play**/**Pause**, **Loop**, the **Frame** and the clip's **End** frame, the model and its skeleton posed together. **Rest** shows the model as it is edited, its skeleton where it was bound. Under its controls, two tabs swap what fills the rest: **Keys** and **Curves**. The Keys track shows the keys of the selected bone, or of every bone with nothing selected, a diamond per frame that has one: click or drag the track to pick a frame, or drag the time's line or its frame box on the numbers, which always pick the frame even over a key, drag a diamond to move those keys, **Delete Key** removes the ones on the current frame and **Key** keys the selected bone's position, rotation and scale there as it is. With **Auto Key** on, moving, turning or scaling a bone or group while a clip is shown keys it on the current frame, like 3ds Max's Auto Key: only what changed, a new curve first keeping the old value at the clip's start, rotations taking the nearest turn, in the order the bone's rotation is already animated in or else XYZ. Frames follow the file's frame rate. The **Curves** tab graphs the selected bone's curves in the shown clip, position, rotation and scale's X red, Y green and Z blue, each shown or hidden from the list on its left, where clicking one selects it. In the graph, dragging a key moves it between its neighbours, dragging one of the selected key's handles sets the slope the curve arrives or leaves with, and dragging anywhere else picks the frame. Below the list, the selected key's **Frame**, **Value**, how the curve **Leaves** it (constant, linear or cubic) and its **In** and **Out** slopes in value per second can be typed in. Slopes move together unless **Broken**, and **Auto** goes back to slopes worked out from the keys around. **Insert Key** adds a key on the current frame where the curve already is, so its shape stays, and **Delete** removes the selected key. Picking and the selection's outlines stay with the model at rest while a clip is shown. Deleting a bone takes it out of its skins, each vertex's remaining weights scaled back to a whole, and a split sub-mesh goes onto a new bone beside its mesh's, bound, skinned and keyed like it. Re-saving an OBJ keeps every object's geometry and numbers exactly, though vertices are written object by object, so their order in the file may change. The model is edited as polygons, like in Blender: a cube is 8 vertices and 6 faces, and **Statistics** counts its vertices, edges, faces and triangles that way, with the size. In Orbit, right drag orbits, middle drag pans and the wheel zooms. In Free, holding right looks around, WASD moves, Q and E go down and up and Shift goes faster, at the speed set in **Settings**. `F` frames the model in both.

Two dropdowns float over the Viewport's top left corner, like Unity's and Blender's toolbars, each showing its current choice: **Gizmo** picks what the gizmo does and which axes it follows, and **Select** picks the selection mode, and **Camera** switches between orbiting the model and flying freely, keeping the view either way. Clicks on them stay with them. A left click in the Viewport selects, pixel-perfect, what the selection mode picks, also on the keys `1` to `5` like Blender's edit modes:

| Key | Mode | A click selects |
|---|---|---|
| `1` | Vertex | The vertex of the clicked face nearest the mouse, a shared vertex as in Blender |
| `2` | Edge | The side of the clicked face nearest the mouse, never a diagonal of its triangles |
| `3` | Face | The whole clicked polygon, like a cylinder's cap |
| `4` | Sub-mesh | The clicked face's sub-mesh |
| `5` | Mesh | The clicked face's mesh |

The selection is highlighted over the model, the **Model** panel opens to it, and the Inspector shows a vertex's position, an edge's length or a face's vertices. Clicking empty space clears it.

The gizmo sits at the selection's centre and moves, turns or scales its vertices, so moving a cube's vertex stretches the three faces around it. The faces around the moved vertices are smoothed again with the Auto Smooth angle as they move, and each drag is one undo step. With nothing selected, the gizmo moves the whole model instead, through the pending transform.

A mesh is an object or group of the file, with a name. A sub-mesh is the part of a mesh drawn with one material, so it is known by its material rather than a name of its own. Right clicking a mesh in the **Model** panel renames it (also `F2`), merges it into another mesh or deletes it, and right clicking a sub-mesh changes its material or splits it into its own mesh.

The **Inspector** follows the selection: what it is, then **Transform**, then what can be done with it:

| Selected | Properties | Operations |
|---|---|---|
| **Vertex**, **Edge** | Its position, or its vertices and length | None, they only move |
| **Face** | Its vertices and material, with **Edit** to change the material | **Merge flat neighbours**, which joins it with the faces lying flat against it into one polygon, and **Triangulate**, which cuts it into triangles |
| **Sub-mesh** | Its mesh, and its material, from the model's own (FBX) or its `.mtl` libraries, with **Edit** to change it and **New** to make one | **Auto Smooth** or **Merge flat faces** only within it, split it into its own mesh |
| **Mesh** | Its name | **Auto Smooth** or **Merge flat faces** only within it, for a part whose file normals are wrong like Sponza's outer walls, delete |

**Edit** opens the material in a popup with everything it has: colour, colour texture, cut-out mask, normal map, emissive colour and texture, roughness and metallic with their textures, shininess, two-sided and the shader. Textures are picked from the project's. **Apply** changes a material stored in the model, like an FBX's, as an undo step saved with the model (FBX materials keep colours, emissive, shininess and textures, they have no place for the PBR values, two-sided or the shader), and writes a `.mtl` library's material straight to its file, keeping the lines it doesn't read, so every model using it changes. **New** makes a material in the project's `materials` folder, in a `.mtl` named after it, gives it to the sub-mesh and opens it.

**Transform** is the same as the gizmo: it moves, turns and scales the selection's vertices around their centre, one undo step per change. With nothing selected, it moves the whole model on screen until **Apply** bakes it into the vertices or **Reset** drops it.

The **Asset** tab next to the Inspector has the tools for the whole model, whatever is selected: pivot to the model's centre or base, resizing with **cm to m** and **m to cm** for models made in other units, the smooth angle with an **Auto Smooth** button that works out the whole model's normals again (the angle is also used for the faces around later edits), flip faces, **Merge flat faces** (like Blender's Limited Dissolve, so a triangulated cube becomes six quads), **Triangulate faces** (the reverse, cut the same way drawing cuts them, so nothing on screen moves), merge by distance, and remove unused vertices, UVs and normals.

Merged faces are always convex, since faces are still cut into a fan of triangles for drawing, so a flat area that can't be one convex polygon, like a roof around a courtyard, becomes several. Faces never merge across UV seams or materials, where the texture bends or mirrors between them, which would stretch it, or with faces bending more than the angle from where the merge started. Joined faces get new normals with the Auto Smooth angle, since the ones they had were made for the faces now gone.

**Edit** undoes and redoes the last 16 edits (`Ctrl+Z`, `Ctrl+Y`). **View** frames the model, sets whether opening a model frames it (**Frame on Open**, on by default, off keeps the camera for reopening a model), and shows or hides the ground, the bounding volume, **Debug Draw Mesh** and the normals. Debug Draw Mesh draws the selected mesh's faces and edges see-through in pale blue over the model, so its back shows too, with the selection in the usual blue on top. Normals are drawn as short lines from the vertices of the selection, or of the whole model, coloured like the Normals draw mode, with a length set as a share of the model's size. Normals hide behind the model's surfaces, while the bounding volume and the selection outline show through them.

### Run the tests

```bash
ctest --test-dir out/build/x64-Debug
```

This also opens the sandbox for a few frames in each editor mode, and the Model Editor, so it needs a GPU.

## Using the editor

### Camera

Hold the **right mouse button** in the Viewport to control the camera. It keeps control until you release, even if the mouse passes over a panel.

| Input | Action |
|---|---|
| Mouse | Look around |
| `W` `A` `S` `D` | Move |
| `E` / `Q` | Move up / down |
| `Left Shift` | Move five times faster |

### Authoring a level

| Where | What you can do |
|---|---|
| **Level** menu | New, Open, Save, Save As |
| **Gizmo** menu | Switch between Selection, Translate, Rotate and Scale, and between World and Local axes |
| **Settings** menu | Draw mode: Lit, Normals (world-space normals as colours), Shadows (white where the sun reaches), Roughness or Metallic (the PBR values in grey), UVs (U as red and V as green over a checker that shows stretching and seams), Emissive (the light the materials give off, black where they give none). An Alpha Test toggle that shows cut-outs as whole faces when off. Sun shadow settings: on or off, map size and the two biases. The camera linear and angular speed, shared by every camera. None of it is saved in levels |
| **Viewport**, left click | Selects the entity of what is under the mouse, pixel-perfect and through cut-out holes, or clears the selection on empty space. Gizmo handles take the click first |
| **Hierarchy**, right click on an entity | Rename, Clone, Delete |
| **Hierarchy**, right click on empty space | Create Entity |
| **Inspector**, right click on empty space | Add Component, greyed out for types already present |
| **Inspector**, right click on a component | Remove Component |

Clones are numbered automatically: cloning `Crate` or `Crate (1)` gives the first free name, such as `Crate (2)`. Entity names can repeat, because entities are told apart by their id.

## Writing an app

An app fills in an `AppConfig` and hands control to the engine. This is a shortened version of the sandbox's [`main.cpp`](samples/sandbox/src/main.cpp):

```cpp
#include <gaia3.h>

#include <components/cameraComponent.h>
#include <components/modelComponent.h>

int main()
{
	AppConfig config;
	config.canvas     = { 2560, 1440 };
	config.title      = "Sandbox";
	config.appPath    = SANDBOX_ASSETS_PATH;
	config.commonPath = GAIA3_ASSETS_PATH;

	// The editor stays off unless the app asks for it
	config.editor.enabled   = true;
	config.editor.docked    = true;
	config.editor.gizmoMode = GizmoMode::Translate;

	if( !App::Init( config ) )
		return 1;

	Level* level = App::GetSession().GetCurrentLevel();

	Entity* camera = level->CreateEntity( "Camera" );
	camera->SetPosition( Vec3( 1.0f, 1.0f, -4.12f ) );
	camera->SetRotation( LookAtQuat( Vec3( 0.0f, 0.0f, 1.0f ), Vec3::V_Up ) );
	camera->AddComponent<FreeCameraComponent>();

	// Components are added empty, then each property is set
	Entity* cube = level->CreateEntity( "Cube" );
	cube->AddComponent<ModelComponent>()->SetModel( "cube" );

	App::Run();
	App::Shutdown();
	return 0;
}
```

### Adding a component

Declare the type, then list the properties to reflect. They are saved with the level and appear in the Inspector without further work.

```cpp
class HealthComponent : public Component
{
	RTTI_DECLARE_COMP( HealthComponent, Component )
public:
	void Update() override;

private:
	float m_Health = 100.0f;
};

RTTI_DEFINE_COMP( HealthComponent,
                  RTTI_PROPERTY( m_Health ) )
```

Override `DrawInspector` for a dedicated editing experience, as `FreeCameraComponent` does for its yaw and pitch. Its `Inspector::Edit...` widgets write each value's name before it, the values of a section lining up in one column; a widget drawn with ImGui directly does the same with `Inspector::PropertyLabel` and a `##` id, as every editor of gaia3 and its samples does. Override `OnPropertyChanged` or `OnTransformChanged` to react to edits.

### Materials, shaders and textures

Materials come in libraries: standard `.mtl` files in `materials/`, named after the file. A library holds one material per `newmtl`, and those names only mean something inside it, so `floor` in `sponza.mtl` never clashes with `floor` in another library:

```text
newmtl floor
Kd 1.0 1.0 1.0
map_Kd floor.png
shader default

newmtl arch
map_Kd arch.png
```

| Line | Meaning |
|---|---|
| `Kd` | Colour, multiplied with the texture |
| `map_Kd` | Texture, looked up by file name in `textures/`. A texture that can't be found uses `error` with a warning |
| `map_d` | Cut-out mask, pixels under half opacity aren't drawn. Its alpha when it has one, otherwise its red channel |
| `map_Bump`, `bump`, `norm` | Tangent-space normal map |
| `shader` | Shader in `shaders/`, a gaia3 extension other tools ignore. `default` when left out |
| `Pr`, `Pm` | PBR roughness and metallic, 0 to 1 |
| `map_Pr`, `map_Pm` | Roughness and metallic textures, read from red and multiplied by `Pr` and `Pm` when given |
| `Ke`, `map_Ke` | Emissive colour and texture, light the surface gives off whatever lights the scene has, like glowing eyes. The texture is multiplied by `Ke`, which can go above 1 for a stronger glow, or used as it is without one. `Ke 0 0 0` turns it off |
| `Ns` | Classic shininess, turned into roughness for materials without `Pr` or `map_Pr`. Without any, roughness is 0.5 and metallic 0 |
| `two_sided` | Draws both sides of each face, for single-sheet geometry like leaves. A gaia3 extension other tools ignore |

A model uses the libraries its `mtllib` lines name, found by file name wherever the `.mtl` is. Each sub-mesh then takes the material its `usemtl` line names from those libraries:

| Case | Material used |
|---|---|
| The name is in one of the model's libraries | That material |
| The face has no `usemtl` | The `default` library |
| The name or the library can't be found | The `error` library, with a warning |

A `ModelComponent` can set a material override, a library used instead of the model's own, with `SetMaterialOverride` or the Inspector's MaterialOverride field. Each sub-mesh then looks up its name in that library, and sub-meshes without a name take its first material, so a cube drawn with the `error` library shows the error texture. The libraries the model already uses can't be chosen, they're greyed out in the Inspector, and changing the model clears the override.

A `ModelComponent` holds its model's `Skeleton`, at rest until something poses it, and draws it in that pose, shadows and picking included: the renderer calls `Renderable::PrepareDraw` once a frame before any pass, where the component builds the skeleton's `SkeletonPose` for the draws. To play a clip, add an `AnimationComponent` to the same entity and set its name with `SetAnimation` or the Inspector's Animation dropdown, with `SetLoopAnimation` and `SetAnimationSpeed` (negative plays backwards). It moves the clip on by the frame time in `Update` and poses the `ModelComponent`'s skeleton. Without a `ModelComponent`, in either order in a level file, it does nothing until one is there.

Shaders are `.glsl` files holding both stages, each one after a `#type vertex` or `#type fragment` line. The default shader draws the material's colour, texture and normal map, lit by the level's directional and point lights with metallic-roughness PBR. Colour textures are turned from sRGB into linear values, lighting adds up in linear, and the result is tone mapped back to sRGB for the screen.

Shaders can share code with `#include "pbr.glsli"`. Include files are `.glsli` resources in `shaders/`, found by name like any resource, so an app can override them. Each one is pasted once per stage, even when several files include it, and compile errors name the file by number, listed in the message, like `1(4)` for line 4 of the first include. The first directional light with `m_bCastShadows` gets a shadow map, drawn with `shadow.glsl`. It covers a box that starts at the light's entity, `m_ShadowSize` wide across the light, and runs `m_ShadowDepth` along it, whatever the camera does, and the light's Inspector shows it. Cut-out materials cast the shape of their cut-out.

A texture can have import settings in a `.meta` file next to it, such as `error.bmp.meta`:

```json
{ "filter": "nearest", "wrap": "repeat", "mipmaps": true }
```

`filter` is `nearest` or `linear`, `wrap` is `repeat`, `mirror` or `clamp`. Anything left out keeps the `V_DefaultColorRGBA` preset.

Normal maps are read the OpenGL way, green pointing up the texture. A DirectX normal map, green pointing down, like Sponza's `_ddn` textures, needs `{ "flipGreen": true }` in its `.meta`, which inverts green once on load.

### Adding a resource type

Each resource type declares its folder and file extensions. The folder is a required argument, so it can't be forgotten.

```cpp
RTTI_DEFINE_RESOURCE( Level,
                      RTTI_RESOURCE_FOLDER( "levels" ),
                      RTTI_RESOURCE_EXTENSIONS( ".lvl" ),
                      RTTI_PROPERTY( m_Entities ) )
```

Saving always writes into the type's folder. A file found in another folder still loads, and shows its whole path, such as `models/stray` for a level inside `models/`. If two files end up with the same name, the one in the type's folder wins and the other is ignored with a warning.

## How it fits together

```mermaid
graph TD
    App --> Window
    App --> Input
    App --> Renderer
    App --> Session
    App -. optional .-> EditorShell
    EditorShell --> LevelEditor

    Session --> ResourceManager
    Session --> Level
    ResourceManager --> Level
    ResourceManager --> Model
    ResourceManager --> Material
    ResourceManager --> Shader
    ResourceManager --> Texture

    Level --> Entity
    Entity --> Component
    Component --> CameraComponent
    CameraComponent --> FreeCameraComponent
    CameraComponent --> OrbitCameraComponent
    Component --> ModelComponent
    Component --> AnimationComponent

    CameraComponent -. registers with .-> Renderer
    ModelComponent -. registers with .-> Renderer
    AnimationComponent -. poses the skeleton of .-> ModelComponent
    ModelComponent -. references .-> Model
    ModelComponent -. material override .-> Material
    Model -. mtllib .-> Material
    Material -. uses .-> Shader
    Material -. uses .-> Texture

    LevelEditor -. edits .-> Level
```

### Conventions

| Topic | Convention |
|---|---|
| Forward direction | `-Z` |
| Matrices | Column-major, `a * b` applies `b` first |
| Quaternions | Hamilton product |
| Euler angles | Degrees, applied in the order Z, X, Y |

### Logging

| Macro | Used for |
|---|---|
| `GAIA_INFO` | Progress and environment details |
| `GAIA_WARN` | Something was wrong, but a result was still accepted |
| `GAIA_ERROR` | An operation failed and returned false, the engine continues |
| `GAIA_ASSERT` | Execution stops in every build, with a breakpoint first in Debug |

## Project layout

```text
gaia3/
├── gaia3/                 Engine static library
│   ├── assets/            Common assets: models, materials, shaders, textures and the editor font
│   └── src/
│       ├── components/    Cameras (FreeCameraComponent, OrbitCameraComponent), ModelComponent, AnimationComponent, lights (DirectionalLightComponent, PointLightComponent)
│       ├── core/          App, Session, logging, type aliases
│       ├── editor/        EditorShell, LevelEditor, EditorGizmo, Inspector widgets, editor style, debug draw
│       ├── gfx/           Renderer, Framebuffer, Model (the GPU resource), Material, Shader, Texture, pick buffer
│       │   └── model/     The model as an asset: ModelAsset, PolygonMesh, ModelData, Skeleton, animation, and in utils/ the ObjFile, FbxDocument and FbxFile formats
│       ├── math/          Vectors, matrices, quaternions, transforms
│       │   └── utils/     Shape topology tables, like BoxTopology's edges and triangles
│       ├── platform/      Window and Input
│       ├── scene/         Level, Entity, Component
│       └── system/        RTTI, Resource, ResourceManager, ResourceRef
├── gaia3_tests/           GoogleTest suite
├── samples/sandbox/       Sample app, and the reference for using the engine
├── samples/modelEditor/   Model Editor sample, its own editor built on EditorShell
├── vcpkg.json             Dependency manifest
└── CMakeSettings.json     Visual Studio configurations
```

## Current limits

- **Lighting:** up to 8 directional and point lights, with a flat ambient term. Only one directional light gets shadows, from a single shadow map over a fixed box, so they get blurrier as the box grows. Without reflections of the surroundings (image-based lighting), metals only shine where a light hits them. Cascaded shadows, point light shadows and image-based lighting are planned.
- **Materials:** only the lines listed in [Materials, shaders and textures](#materials-shaders-and-textures) are read from `.mtl` files.
- **Model formats:** OBJ and binary FBX, read and written. glTF and text FBX are planned. The Model Editor doesn't yet warn about unsaved changes when opening another model.
- **Animation:** clips play one at a time, without blending between them, and a clip's layers replace each other rather than blend. Only bones' positions, rotations and scales are animated. Bounding volumes and picking use the model at rest. Keys go into a clip's first layer; new clips and layers aren't made yet, and weighted slopes are read and edited as plain ones
- **Cameras:** the renderer uses one camera, and extra ones are ignored. Choosing a render target per camera is planned.
- **Undo:** the level editor has no undo or redo yet, and no warning about unsaved changes. Both are planned.
- **Selection:** one entity at a time, without hover highlighting or box select.
- **Hierarchy:** entities have no parents.
- **OBJ files:** only positive face indices are supported.
- **Platform:** built and tested on Windows with MinGW UCRT64.

## Dependencies

Installed through vcpkg from [`vcpkg.json`](vcpkg.json):

| Library | Used for |
|---|---|
| [GLFW](https://www.glfw.org/) | Window and input |
| [glad](https://glad.dav1d.de/) | OpenGL loading |
| [Dear ImGui](https://github.com/ocornut/imgui) | Editor interface, docking branch |
| [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo) | Viewport gizmos |
| [JsonCpp](https://github.com/open-source-parsers/jsoncpp) | Level serialization |
| [spdlog](https://github.com/gabime/spdlog) | Logging |
| [stb_image](https://github.com/nothings/stb) | Reading BMP, PNG, JPEG and TGA textures |
| [GoogleTest](https://github.com/google/googletest) | Tests |

The editor font is [Cascadia Mono](https://github.com/microsoft/cascadia-code), included under the SIL Open Font License. See [`LICENCE_OFL.txt`](gaia3/assets/fonts/LICENCE_OFL.txt).

## License

gaia3 is released under the [MIT License](LICENSE). The font and the libraries above keep their own licenses.
