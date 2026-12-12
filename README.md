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
- Frustum culling of the main and shadow passes through a dynamic bounding volume hierarchy of each renderable's world box, a skinned model's box holding every pose. Each renderable keeps a handle, its slot in the renderer, that stays the same while others come and go
- CPU raycasts of the scene, `Renderer::RaycastWorld`, through the same tree and then each model's own tree of its triangles, built the first time a ray is cast
- The driver's debug output goes to the log, each message once, from a debug context in Debug builds
- Wavefront `.obj` models, where each object or group becomes a mesh with one sub-mesh per material
- `ModelAsset` keeps a whole model for editing, whatever file it came from, with nothing of any file format in it: a `SkeletonData` of bones, each with a name, a parent and its place inside it, under a root matrix that turns the file's axes and units into the engine's; meshes, each on a bone and moving with it, with a skin of the bones that bend it; its materials and the `.mtl` libraries they are in; and an `AnimationLibrary` of clips keying the bones' positions, rotations and scales. A bone is a joint or a group, and keeps where it was when skins were bound to it. Every format reads into one and writes from one; an OBJ object becomes a mesh on a root bone of its own. Draw data has one mesh per mesh, so their indices match
- `FbxDocument` reads and writes binary FBX files (7.4, and the 64-bit 7.5 and later) as a tree of nodes, every value kept with its type, so writing gives back the same file. Arrays are inflated when read and compressed again when written, and the text form can be written for reading and comparing. `FbxFile` turns them into a `ModelAsset` and back. FBX's own terms, its transform parts, curve nodes and property names, stay in `gfx/model/utils` with the readers and writers
- `FbxFile` reads FBX models: every Model becomes a bone placed by its whole FBX transform (pre and post rotations and pivots included), LimbNodes as joints, a Mesh geometry becomes a mesh on its model's bone with its normals and UVs per vertex and its geometric transform baked in, and materials become the model's own, with their diffuse, transparency, emissive and normal textures found by file name. Values stay in the file's axes and units, the skeleton's root matrix turns them into the engine's Y up and meters. Skins become each mesh's weights, one list of bones per position, with the bones' bind matrices; the bind pose marks the bones bound and where; and animation stacks become clips with their layers. A bone whose transform is plain translation, rotation and scaling keeps its curves and every key as the file stores them, in its rotation order; one with pivots, offsets or pre and post rotations is baked into linear keys once a frame. Saving writes the whole file from the asset, laid out as the FBX SDK writes it so other tools read it: bones as Mesh, LimbNode or Null models with their plain transforms, meshes with indexed normals and UVs, materials and their textures, skins, the bind pose, every clip's keys as they are, the axes, units and frame rate. Rotations animated in another order than their bone's are sampled into it once a frame, and a library material is written by name, which the Model Editor fills in from its `.mtl` first
- `PolygonMesh` is one geometry as the file has it: shared positions and polygons with any number of vertices, cut into triangles only for drawing, with each polygon naming its material
- Skeletal animation on the GPU: a model with skins or clips is drawn with a palette of matrices, each vertex following up to four of them, weighed, in the default, shadow and pick shaders. Each skin bone gets one, and each mesh one for its vertices no bone moves, so meshes move with their bone too. `AnimationLibrary::Sample` puts every bone at its default, then evaluates a clip's curves at a time (constant, linear and cubic keys, with the file's slopes or slopes worked out from the keys around) into the bones' positions, rotations, as Euler angles in each channel's order, and scales; `Skeleton::Pose` then places them. `ModelComponent` plays a clip by name, looping or once, at any speed, and `Time::GetFrameTime` gives the seconds each frame takes (`Time` also counts frames, the frame rate and the time since start, and `Input` is reached the same way, through static calls like `Input::IsKeyDown`)
- Material libraries from `.mtl` files, each material with a color, textures, a cut-out mask, a normal map, metallic-roughness PBR values or textures, a shader and an optional two-sided flag
- Metallic-roughness PBR lighting (GGX) in linear color, tone mapped for the screen
- Shaders in `.glsl` files, with both stages in one file
- BMP, PNG, JPEG and TGA textures, with optional import settings for filtering, wrapping and mipmaps
- Texture formats and sampling described by `TextureProperties`, with presets shared by textures and render targets
- Missing materials and textures draw with a recognizable error texture
- One camera, with mouse look and WASD movement

**Editor**
- Docked layout with Hierarchy, Viewport and Inspector panels, built on ImGui
- Create, clone, rename and delete entities, and add or remove components
- Icons drawn in code by `EditorIcons`, so there is no font or image to load and they stay sharp at any size. Each button's tooltip names it
- The lights and cameras without a model show as icons in the Viewport, where a click selects them. They hide while the game plays, and the camera seen through has none
- Play, Pause and Step buttons over the Viewport. Play runs the game on the open level, Stop puts the level back as it was, and Step advances a paused game by 1/60 s. The camera is the editor's, so it moves in every state and stays where it is. Apps without the Level Editor play from the start
- Components update as the game advances, with its timestep (`Component::Update( deltaTime )`). One that also has to update while stopped or paused returns `UpdateGroup::Always` from `GetUpdateGroup`
- Translate, rotate and scale gizmos in the Viewport, along the world's axes or the entity's own. Scale has a square between each two axes to scale both at once, and its center scales all three
- Debug shapes from anywhere for one frame: `debugDraw::DrawLine`, `DrawTriangle` and `DrawBox` (wire or solid), hidden behind surfaces or drawn on top, blended by their color's alpha
- `Color` properties, like a light's, get a color picker in the Inspector
- Unity and Unreal inspired theme that follows the Windows display scale
- Off by default, each app turns it on through `AppConfig`
- Built on `EditorShell`, which holds the ImGui setup, viewport, gizmo and Settings menu. `LevelEditor` adds the level tools and is the default, and an app can supply its own editor with `AppConfig::createEditorFn`

**Foundations**
- Math library: vectors, matrices, quaternions and transforms, 3D and 2D bounding boxes, polygon geometry, and a CPU rasterizer that projects points to pixels and tells what a camera sees
- `Color` (red, green, blue and alpha) for lights, materials and debug shapes, saved as `r`, `g`, `b`, `a`
- Rigid bodies: a `RigidBodyComponent` moves its entity as a static, kinematic or dynamic body, with gravity, forces and impulses, turning as hard as the shape of its `ColliderComponent` (sphere, box or capsule) says. A collider can also be a model's triangles, for floors and walls that never move. The level's `PhysicsWorld` moves them in steps of the same length, 60 a second or as many as `AppConfig::physicsRate` says, whatever the frame rate. Entities are drawn between the last two steps, so they move evenly, and moving an entity moves its body. Each step finds the pairs of colliders near enough to touch, by their boxes and their Type and Include flags, then where those touch: up to four points, each with its depth, along one normal. Nothing pushes them apart yet
- An object that derives from `EventDispatcher`, as entities do, sends typed events to the member functions subscribed to them. Any struct is an event, the function's parameter says which one it takes, and an object that derives from `EventListener`, as components do, unsubscribes when destroyed or removed from its entity. An entity sends `TransformChanged` to the components that call `Subscribe( GetOwner(), &MyComponent::OnTransformChanged )`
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

Tests can be switched off with `-DGAIA3_BUILD_TESTS=OFF`, and samples, labs and tools with `-DGAIA3_BUILD_SAMPLES=OFF`. `-DGAIA3_USE_PCH=OFF` builds the engine without its precompiled header, which checks that every file includes what it uses. CMake adds the precompiled header to engine files itself, so they don't include it.

### Run the sandbox

```bash
./out/build/x64-Debug/samples/sandbox/sandbox.exe
```

| Argument | Effect |
|---|---|
| `-no_editor` | Runs the game alone, full window |
| `-no_dock` | Uses the floating editor layout: the game in the whole window, the editor's windows over it |
| `-frames N` | Closes after `N` frames |
| `-level name` | Opens that level at startup instead of the default one |

### Run the Geometry Lab

A lab is a floating editor over the whole window that shows part of the engine one scene at a time. This one shows the geometry library, from its shapes and their transforms to closest points, overlaps, raycasts, bounding volumes, bounding volume hierarchies and frustum culling. Pick a scene in **Scenes** or with the left and right arrows, **Reload** puts the current one back as it started, click a shape or near its cross to move it with the gizmo, and read the results in **Scene**. Right drag orbits, middle drag pans and the wheel zooms. The Raycast, Bounding volumes and Bounding volume hierarchy scenes also work on the labs' shared models in `labs/_common/assets/models`: a teapot, Suzanne and the Stanford bunny and dragon, the dragon's 200 thousand triangles slow in a Debug build.

```bash
./out/build/x64-Debug/labs/geometryLab/geometryLab.exe
```

| Argument | Effect |
|---|---|
| `-frames N` | Closes after `N` frames |

### Run the Physics Lab

Another lab, with the same windows and keys as the Geometry Lab, that shows the physics. For now it shows contacts: between two shapes, how the separating axis theorem (SAT) finds them for two boxes, between a shape and a mesh, and between many bodies drifting in a `PhysicsWorld`. Each contact point shows how deep the shapes overlap in red and the normal in yellow. It takes `-frames N` too.

```bash
./out/build/x64-Debug/labs/physicsLab/physicsLab.exe
```

### Run the Model Editor

A tool to edit one model at a time, built on the same `EditorShell`. It works on a project's assets, its own `tools/modelEditor/assets` by default, whose `models` folder is made on the first save. To edit the sandbox's models, point it there:

```bash
./out/build/x64-Debug/tools/modelEditor/modelEditor.exe -project samples/sandbox/assets -model sponza
```

| Argument | Effect |
|---|---|
| `-project path` | Uses that assets folder as the project instead of the editor's own, `tools/modelEditor/assets` |
| `-model name` | Opens that model of the project at startup, its `.gmodel` when it has one |
| `-frames N` | Closes after `N` frames |

**File** works like 3ds Max's: **Load** and **Save** are for the Model Editor's own file, a `.gmodel`, like a Blender `.blend`, and **Import** and **Export** for `.obj` and `.fbx`. A `.gmodel` keeps everything being edited: it is the binary FBX document Export writes, with one more node for what FBX can't hold, the materials whole as `.mtl` text, the material libraries, which meshes are hidden and the primitives' sizes, so a primitive is still one after loading. Everything works by name inside the project, never by path: a `.gmodel` is a resource the ResourceManager finds in the project's `models` folder beside the `.obj` and `.fbx` files, registered only by the Model Editor, so the game doesn't see it. **Load** lists the project's `.gmodel` files and **Import** its `.obj` and `.fbx` models, an imported one having no `.gmodel` until it is saved. **Save** (`Ctrl+S`) writes the `.gmodel` the model was loaded from or last saved as, asking for a name the first time, and **Save As** asks for a name, both into the project's `models` folder. **Export** writes there too, as `.obj` or `.fbx` by the name's extension, `.fbx` without one, starting from the name it was imported or last exported as, and leaves the model unsaved, so the game can use it right away. Both warn when the file is already there. An exported FBX is whole, with its bones, skins, bind pose, materials and clips, its pivots and pre-rotations baked into plain transforms and its library materials copied in; OBJ can't hold the hierarchy, bones or animation, so exporting `.obj` logs what it leaves out. The model's name shows a `*` while it has unsaved changes. Files are written exactly as they read back, numbers included, and materials stay in their `.mtl` files. The **Model** panel shows the model's hierarchy: each bone (an OBJ object's, or an FBX mesh, bone or group), a bone carrying a mesh shown as that mesh with its sub-meshes and materials, then its children, and outlines the selected one in the viewport. It has two sections: **Meshes**, and **Skeleton** when the model has bones, with a toolbar to turn the bone drawing on and off and to expand or collapse the whole list. Bones are labeled, skinned meshes say so, and selecting one opens its parents. The skeleton can be drawn over the model, off by default. A bone is a place: each joint is a small cross, and a joint away from its parent joint is drawn with the engine's `bone` model from the parent to it, so a root is only a reference frame and nothing is guessed. The selected bone is in blue, and a click near a joint picks it before the bones meeting there. A selected bone or group can be moved, turned and scaled with the gizmo or its Transform fields, which show its place inside its parent in the file's units, its children moving along. A bone the file bound a skin to is edited like in Blender's armature edit mode: its bind pose and the skin's bind matrices move with it, so the mesh stays where it is and is tied to the bone where it now is, and the animation then moves it from there. Its own transform follows when it matched the bind pose, otherwise it is the animation's rest and stays. While a clip is shown, moving a bone keys it instead, see the Timeline. Bones can be deleted, and added: **Add bone** in the Asset tab adds a root bone at the model's origin, and a bone's **Add child bone** carries on from it the way it points. New bones are named like Blender's, Bone, Bone.001 and on, and in a model with bound bones they are bound where they are added. With vertices selected in a model with bones, the Inspector's **Weights** section lists the bones moving them, each with its weight averaged over the selection: changing one sets it on every selected vertex, the other bones scaled to make up the rest like Blender's auto normalize, and `x` takes a bone off. **Assign to** gives them a bone at the **Weight** above it, adding the bone to the mesh's skin, or giving the mesh a skin, when needed, and **Normalize** makes each vertex's weights add up to 1. The Skeleton toolbar's **Weights** colors the skinned meshes by how much the last selected bone moves them, blue for none to red for all, bending with the pose. To test weights without a clip, its **Pose** works like Blender's Pose Position: in Object mode, turning or moving a bone with the gizmo or the Inspector's Transform poses it and the skinned meshes bend with their weights, while the rest pose stays as it is. The pose is only the editor's, not saved, undone or marking the model changed, **Reset Pose** puts every bone back at rest, Edit mode shows the meshes at rest until Object mode again, and a shown clip's own pose takes over. Added bones are saved to FBX as bones, with a skeleton attribute and their bind pose. The Inspector shows whether a bone is a joint or a group, a mesh's skin, how many vertices a bone moves and a selected vertex's weights; the Asset tab lists the skins and the animation clips with their length. The **Timeline**, along the bottom under the Viewport, its **Statistics** and the Inspector, plays and keys them: pick a clip, then **Play**/**Pause**, **Loop**, the **Frame** and the clip's **End** frame, the model and its skeleton posed together. **Rest** shows the model as it is edited, its skeleton where it was bound. Under its controls, two tabs swap what fills the rest: **Keys** and **Curves**. The Keys track shows the keys of the selected bone, or of every bone with nothing selected, a diamond per frame that has one: click or drag the track to pick a frame, or drag the time's line or its frame box on the numbers, which always pick the frame even over a key, drag a diamond to move those keys, **Delete Key** removes the ones on the current frame and **Key** keys the selected bone's position, rotation and scale there as it is. With **Auto Key** on, moving, turning or scaling a bone or group while a clip is shown keys it on the current frame, like 3ds Max's Auto Key: only what changed, a new curve first keeping the old value at the clip's start, rotations taking the nearest turn, in the order the bone's rotation is already animated in or else XYZ. Frames follow the file's frame rate. The **Curves** tab graphs the selected bone's curves in the shown clip, position, rotation and scale's X red, Y green and Z blue, each shown or hidden from the list on its left, where clicking one selects it. In the graph, dragging a key moves it between its neighbors, dragging one of the selected key's handles sets the slope the curve arrives or leaves with, and dragging anywhere else picks the frame. Below the list, the selected key's **Frame**, **Value**, how the curve **Leaves** it (constant, linear or cubic) and its **In** and **Out** slopes in value per second can be typed in. Slopes move together unless **Broken**, and **Auto** goes back to slopes worked out from the keys around. **Insert Key** adds a key on the current frame where the curve already is, so its shape stays, and **Delete** removes the selected key. Picking and the selection's outlines stay with the model at rest while a clip is shown. Deleting a bone takes it out of its skins, each vertex's remaining weights scaled back to a whole, and a split sub-mesh goes onto a new bone beside its mesh's, bound, skinned and keyed like it. Re-saving an OBJ keeps every object's geometry and numbers exactly, though vertices are written object by object, so their order in the file may change. The model is edited as polygons, like in Blender: a cube is 8 vertices and 6 faces, and **Statistics** counts its vertices, edges, faces and triangles that way, with the size. In Orbit, right drag orbits, middle drag pans and the wheel zooms. In Free, holding right looks around, WASD moves, Q and E go down and up and Shift goes faster, at the speed set in **Settings**. `F` frames the model in both.

**Help > Shortcuts** lists every key. The keys are few on purpose: `Q`, `W`, `E` and `R` set the gizmo to none, move, turn and scale like Unity, `Delete` deletes, and the rest is in the Viewport's right-click menu. The letters wait while a held mouse button moves the camera, since flying uses them too.

Buttons and dropdowns float over the Viewport's top left corner, like Unity's and Blender's toolbars, with a tooltip each. The first icons pick what the gizmo does, and **World** or **Local** which axes it follows. The cubes pick what a click selects: vertices, edges, faces or sub-meshes, which go to **Edit Mode**, or whole meshes, which is **Object Mode** (`Tab` switches between the two). **Camera** switches between orbiting the model and flying freely, keeping the view either way, and **View** looks from the front, back, right, left, top or bottom, like Blender's numpad views on `F1`, `F2` and `F3`, `Ctrl` for the opposite side. A view is orthographic, with a grid through the origin in its plane in place of the ground, until it is orbited away; `F4` switches between orthographic and perspective. In perspective, once there is a model, the grid lies on the floor around the origin; the menu bar's **View > Grid** hides it in both. Clicks on them stay with them.

Object mode, the start, works with whole meshes and bones like Blender's: a left click in the Viewport selects the clicked mesh, and the gizmo or the Inspector's Transform moves, turns and scales it by its bone, its children along. Edit mode works inside a mesh: a left click selects, pixel-perfect, what the selection mode picks, set on the keys `1` to `4`, which also go to Edit mode, like Blender's edit modes:

| Key | Mode | A click selects |
|---|---|---|
| `1` | Vertex | The vertex of the clicked face nearest the mouse, a shared vertex as in Blender |
| `2` | Edge | The side of the clicked face nearest the mouse, never a diagonal of its triangles |
| `3` | Face | The whole clicked polygon, like a cylinder's cap |
| `4` | Sub-mesh | The clicked face's sub-mesh |

The selection is highlighted over the model, the **Model** panel opens to it, and the Inspector shows a vertex's position, an edge's length or a face's vertices, or how many are selected. Clicking empty space clears it, Edit mode staying on its mesh. Like Windows, `Ctrl`+click adds to the selection or takes off what is already in it, `A` selects everything and `Alt+A` nothing, and dragging a rectangle in the Viewport selects what is inside it, `Ctrl`+drag adding to it. A rectangle only takes what is seen, unless **Through** (`Alt+Z`, like Blender's X-ray) is on: vertices inside it, and edges and faces with any part in it, so a corner of a face is enough. Seen faces are those showing at some pixel of the rectangle, seen edges those showing somewhere along them away from their ends, and Through takes whatever overlaps. It is worked out on the CPU from the model at rest, with a small depth map of just the rectangle, while single clicks still use the GPU's pick pass. In Object mode, clicks, the Model panel's rows, like Explorer (`Ctrl`+click adds or takes off a row, `Shift`+click selects the rows from the last one clicked, a right click on a selected row keeps the selection), and rectangles select several meshes, a rectangle taking every mesh with a face it touches like Edit mode's faces, and bones while their joint is in it while they are drawn, which the gizmo then moves together, each bone under another one moving with it; the Inspector shows the last one picked. Several faces can be merged with their flat neighbors or triangulated at once.

A right click in the Viewport, released without turning the camera, opens a menu at the mouse, the face under it outlined in orange while it is open, beside the selection's blue: **Add** a shape or a root **Bone** there, **Delete** (`Delete`), in Object mode the armature tools below and, in Edit mode, **Extrude Faces**, **Extrude Individual Faces**, **Subdivide**, **Merge at Center**, **Merge Collapse** and **Weld**, like Blender's. Delete removes the selected meshes and bones in Object mode; in Edit mode the selected faces, or the faces along the selected edges or around the selected vertices, or the selected sub-mesh's faces, keeping the vertices other faces still use. Extrude copies the selected faces' vertices, joins them to where they were with a quad along each side, only around the outside of the selection unless individual, and leaves the faces selected with the gizmo on Translate to pull them out; the new vertices keep the weights of the ones they came from. Subdivide cuts the selected quads into even bands like Blender's Loop Cut, **Cuts** loops giving one band more (2 by default, so 3 bands), and leaves the bands selected. Its **Axis** is the direction the bands stack along: **Auto** cuts each quad's longer sides, the more upright ones when they are even, and carries the cut on across the selected quads it runs into, so the selected sides of a cylinder get rings all round; **X**, **Y** and **Z** pick it in the mesh's own space. The faces around get the new vertices on their sides, so nothing comes apart, the new vertices taking their UVs and weights from the side they are on; for a wider middle band, scale its two loops apart. Merge joins the selected vertices into one at their middle, or each group an edge links into its own, averaging their weights, and drops the faces left with under three corners. Weld joins only the selected vertices on the same spot, within the Asset tab's merge distance, then takes out the faces left doubled on them, so selecting the meeting rings of cylinders joined into one mesh, with **Through** to get both, and welding leaves one closed shape; Object mode's **Join and Weld** does the same for whole meshes. The faces around are smoothed again with the Auto Smooth angle, and each is one undo step.

A mesh's own transform is its bone's: in Object mode the gizmo and the Inspector's Transform move, turn and scale that, leaving the vertices as they are, while Edit mode moves the vertices. With the gizmo on **Local** it follows the active mesh's axes in both modes. The pivot, where a mesh turns and scales around, is its transform's origin, and the right-click **Pivot** menu moves it without moving the mesh, like 3ds Max's: **Affect Pivot Only** makes the gizmo move and turn the pivot instead, **Pivot to Center** and **Pivot to Bottom** put it at the middle of the mesh or of its bottom, and in Edit mode **Pivot to Selection** at the middle of the selected vertices, like the center of a sphere on top of joined cylinders. The bones under the mesh stay where they are, a primitive becomes a plain mesh, and a skinned mesh, whose vertices follow its skin, keeps its pivot.

The armature tools work like Blender's, the active bone being the last one picked. **Extrude Bone** adds a child joint past the selected one, as far as the selected one is from its parent, selects it and puts the gizmo on Translate to place it. **Join** moves the other selected meshes into the active one where they are, like Blender's Join, their weights following the same bones, and **Join and Weld** also merges the vertices they share within the Asset tab's merge distance and takes out the faces left doubled on them, so a cylinder added on a cylinder's top and welded is one closed shape; with no shared vertices it logs that they are joined as separate pieces. A primitive joined into is a plain mesh after. **Parent** puts the other selected meshes and bones under the active one keeping them where they are (**Object (Keep Transform)**), which is all a robot of rigid parts needs; skins them to the active bone with every vertex on it (**Bone, Rigid Skin**); or skins the selected meshes to the nearest bones (**With Automatic Weights**), a rough version of Blender's to touch up in the Weights section. A joint's bone runs from it to each child joint, which it swings, so the joint at the elbow owns the forearm; one without children carries on its parent's way for half its length, like a hand past the wrist. Each vertex is all its nearest bone's, except within **Blend** of either end, a share of the bone's length up to half, where it shades into the bone on the other side of that joint, half and half right on it, so a limb bends smoothly at its joints and stays rigid between them; at most three bones per vertex, and a Blend of 0 gives each vertex to one bone. A joint whose Inspector **Deform** is off, like Blender's, such as a root under the feet that only carries the rest, is left out, its Model panel row reading `bone, no deform`; weights it already has stay, and the setting is saved in the `.gmodel`. **Clear Parent** takes them out, keeping them where they are; a parented bone's keys stay as they were, in its new parent's space. **Symmetrize Bones** copies the selected joints named for a side, like `Arm.L`, `L_Arm` or `LeftArm`, mirrored across X onto the other side's bones, adding the missing ones under their parent's mirror, or with no joint selected every one. In Edit mode, **Bind to Bone** puts the selected vertices, or the whole mesh, all on one bone.

Edit mode edits every shown mesh at once, hide one with its eye to leave it out. A click, a rectangle and `A` select the vertices, edges or faces of all of them, `Ctrl`+click adding from another mesh, and the mesh last clicked is the active one, whose single vertex, edge or face the Inspector details; elements of several meshes only show how many. The **Model** panel's rows select like in Object mode, `Ctrl` and `Shift` included, a mesh's row taking all of it as vertices, edges or faces and showing selected while any of it is. The gizmo moves them all around their common center, and Delete, Extrude, Merge (within each mesh), Bind to Bone, Merge flat neighbors and Triangulate work on each mesh, as one undo step. In Edit mode what a click picks is drawn over every shown mesh: a small wire box on each vertex in Vertex mode, a line along each polygon side with a box at its ends in Edge and Face modes, and the sides alone for sub-meshes, hidden behind the surface. With **Through** on they are drawn again faintly over everything, so what a rectangle takes behind the model shows too. The selection's lines, and the boxes of every vertex of a selected vertex, edge or face, are drawn in the highlight color over the rest. **View > Wireframe in Edit Mode** turns it off.

In Edit mode the gizmo sits at the selection's center and moves, turns or scales its vertices, a whole mesh's or sub-mesh's too when one is selected, so moving a cube's vertex stretches the three faces around it. The faces around the moved vertices are smoothed again with the Auto Smooth angle as they move, and each drag is one undo step. With nothing selected, the gizmo moves the whole model instead, through the pending transform.

A mesh is an object or group of the file, with a name. A sub-mesh is the part of a mesh drawn with one material, so it is known by its material rather than a name of its own. The eye at the end of a mesh's row in the **Model** panel hides it: it is no longer drawn, casts no shadow and can't be picked, selected by a rectangle or `A`, and hiding it takes it out of the selection. Its row stays, dimmed, and the eye shows it again. Hiding isn't an edit, so it isn't undone, doesn't need saving and isn't saved. Right clicking a mesh in the **Model** panel renames it (also a double-click on it), joins the other selected meshes into the active one, or joins and welds them, when it is among several selected, or deletes it, and right clicking a sub-mesh changes its material or splits it into its own mesh.

The **Inspector** follows the selection: what it is, then **Transform**, then what can be done with it:

| Selected | Properties | Operations |
|---|---|---|
| **Vertex**, **Edge** | Its position, or its vertices and length | None, they only move |
| **Face** | Its vertices and material, with **Edit** to change the material | **Merge flat neighbors**, which joins it with the faces lying flat against it into one polygon, and **Triangulate**, which cuts it into triangles |
| **Sub-mesh** | Its mesh, and its material, from the model's own (FBX) or its `.mtl` libraries, with **Edit** to change it and **New** to make one | **Auto Smooth** or **Merge flat faces** only within it, split it into its own mesh |
| **Mesh** | Its name | **Auto Smooth** or **Merge flat faces** only within it, for a part whose file normals are wrong like Sponza's outer walls, delete |

**Edit** opens the material in a popup with everything it has: color, color texture, cut-out mask, normal map, emissive color and texture, roughness and metallic with their textures, shininess, two-sided and the shader. Textures are picked from the project's. **Apply** changes a material stored in the model, like an FBX's, as an undo step saved with the model (FBX materials keep colors, emissive, shininess and textures, they have no place for the PBR values, two-sided or the shader), and writes a `.mtl` library's material straight to its file, keeping the lines it doesn't read, so every model using it changes. **New** makes a material in the project's `materials` folder, in a `.mtl` named after it, gives it to the sub-mesh and opens it.

**Transform** is the same as the gizmo: it moves, turns and scales the selection's vertices around their center, one undo step per change. With nothing selected, it moves the whole model on screen until **Apply** bakes it into the vertices or **Reset** drops it.

The **Asset** tab next to the Inspector has the tools for the whole model, whatever is selected: pivot to the model's center or base, resizing with **cm to m** and **m to cm** for models made in other units, the smooth angle with an **Auto Smooth** button that works out the whole model's normals again (the angle is also used for the faces around later edits), flip faces, **Merge flat faces** (like Blender's Limited Dissolve, so a triangulated cube becomes six quads), **Triangulate faces** (the reverse, cut the same way drawing cuts them, so nothing on screen moves), merge by distance, and remove unused vertices, UVs and normals.

Merged faces are always convex, since faces are still cut into a fan of triangles for drawing, so a flat area that can't be one convex polygon, like a roof around a courtyard, becomes several. Faces never merge across UV seams or materials, where the texture bends or mirrors between them, which would stretch it, or with faces bending more than the angle from where the merge started. Joined faces get new normals with the Auto Smooth angle, since the ones they had were made for the faces now gone.

**Add** makes a **Cube**, **UV Sphere** or **Cylinder** as a new mesh on its own bone, the first one at the origin where the floor grid is centered, named like Blender's, Cube, Cube.001 and on, at once with Blender's sizes in meters (a 2 m cube, a 1 m sphere of 32 segments and 16 rings, a 1 m cylinder 2 m deep with 32 sides). Like 3ds Max's parametric objects, it stays a primitive, with its shape framed as a tag after its name in the **Model** panel, and the Inspector changes its sizes while the mesh is selected: a cube's width, height and depth, a sphere's radius, segments and rings, a cylinder's radius, depth, sides and height segments, the bands along its sides that can each be scaled on its own. Each drag is one undo step, and a mesh of one material keeps it. The moment an edit changes its geometry or weights, or bakes a transform into it, it becomes a plain mesh, like 3ds Max's Convert to Editable Poly; moving, renaming or recoloring it keeps it a primitive. The shape, like the eye, lives in the editor's working copy of the model beside what the file loaded, so files keep only its polygons. From the menu bar the shape sits at the origin. From the Viewport's right-click menu on a face it sits on that face, its bottom on the face's center and its up along the face's normal, so on a wall it stands out of it: on a rectangle a cube takes its width and depth and lines up with it, and on a round face, a regular polygon of five sides or more, a cylinder takes its radius and sides, so a cylinder added on a cylinder's top carries it on exactly, and a sphere takes them too and is centered on it, its equator on the face's outline, to round off a cylinder's end like a capsule. Off the model it goes where the click was, on the plane through the origin facing the view most (the floor seen from above, a wall seen from the front, like the grid of an orthographic view). Either way it is in meters whatever the file's units and axes, on the default material with UVs and normals, and is selected; in Edit mode it stays in Edit mode with all of the new mesh selected and nothing else, like Blender's. **File > New** then **Add > Cube** is the usual start for a model of your own.

**Edit** undoes and redoes the last 16 edits (`Ctrl+Z`, `Ctrl+Y`). **View** frames the model, sets whether opening a model frames it (**Frame on Open**, on by default, off keeps the camera for reopening a model), and shows or hides the ground, the bounding volume, **Debug Draw Mesh**, the Edit mode wireframe and the normals. Debug Draw Mesh draws the selected mesh's faces and edges see-through in pale blue over the model, so its back shows too, with the selection in the usual blue on top. Normals are drawn as short lines from the vertices of the selection, or of the whole model, colored like the Normals draw mode, with a length set as a share of the model's size. Normals hide behind the model's surfaces, while the bounding volume and the selection outline show through them.

### Run the tests

```bash
ctest --test-dir out/build/x64-Debug
```

This also opens the sandbox for a few frames in each editor mode, the Model Editor, the Geometry Lab and the Physics Lab, so it needs a GPU.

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
| **Gizmo** menu, or the icons at the Viewport's top left | Switch between Selection, Translate, Rotate and Scale, and between World and Local axes |
| **Settings** menu | Draw mode: Lit, Normals (world-space normals as colors), Shadows (white where the sun reaches), Roughness or Metallic (the PBR values in gray), UVs (U as red and V as green over a checker that shows stretching and seams), Emissive (the light the materials give off, black where they give none). An Alpha Test toggle that shows cut-outs as whole faces when off. Sun shadow settings: on or off, map size and the two biases. Frustum culling on or off, with how many renderables each pass drew and culled. The camera linear and angular speed, shared by every camera. None of it is saved in levels |
| **Viewport**, left click | Selects the entity of what is under the mouse, pixel-perfect and through cut-out holes, or clears the selection on empty space. Gizmo handles take the click first, then the icons of lights and cameras |
| **Hierarchy**, right click on an entity | Rename, Clone, Drop to Surface (moves it down onto what is below, with a CPU raycast), Delete |
| **Hierarchy**, right click on empty space | Create Entity |
| **Inspector**, right click on empty space | Add Component, grayed out for types already present |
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
	config.appPath    = PROJECT_ASSETS_PATH;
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
	camera->SetRotation( MakeLookAtQuat( Vec3( 0.0f, 0.0f, 1.0f ), Vec3::V_Up ) );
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

Override `DrawInspector` for a dedicated editing experience, as `FreeCameraComponent` does for its yaw and pitch. Its `Inspector::Edit...` widgets write each value's name before it, the values of a section lining up in one column; a widget drawn with ImGui directly does the same with `Inspector::PropertyLabel` and a `##` id, as every editor of gaia3 and its samples does. Override `OnPropertyChanged` to react to edits, and subscribe to the entity's `TransformChanged` to react when it moves.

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
| `Kd` | Color, multiplied with the texture |
| `map_Kd` | Texture, looked up by file name in `textures/`. A texture that can't be found uses `error` with a warning |
| `map_d` | Cut-out mask, pixels under half opacity aren't drawn. Its alpha when it has one, otherwise its red channel |
| `map_Bump`, `bump`, `norm` | Tangent-space normal map |
| `shader` | Shader in `shaders/`, a gaia3 extension other tools ignore. `default` when left out |
| `Pr`, `Pm` | PBR roughness and metallic, 0 to 1 |
| `map_Pr`, `map_Pm` | Roughness and metallic textures, read from red and multiplied by `Pr` and `Pm` when given |
| `Ke`, `map_Ke` | Emissive color and texture, light the surface gives off whatever lights the scene has, like glowing eyes. The texture is multiplied by `Ke`, which can go above 1 for a stronger glow, or used as it is without one. `Ke 0 0 0` turns it off |
| `Ns` | Classic shininess, turned into roughness for materials without `Pr` or `map_Pr`. Without any, roughness is 0.5 and metallic 0 |
| `two_sided` | Draws both sides of each face, for single-sheet geometry like leaves. A gaia3 extension other tools ignore |

A model uses the libraries its `mtllib` lines name, found by file name wherever the `.mtl` is. Each sub-mesh then takes the material its `usemtl` line names from those libraries:

| Case | Material used |
|---|---|
| The name is in one of the model's libraries | That material |
| The face has no `usemtl` | The `default` library |
| The name or the library can't be found | The `error` library, with a warning |

A `ModelComponent` can set a material override, a library used instead of the model's own, with `SetMaterialOverride` or the Inspector's MaterialOverride field. Each sub-mesh then looks up its name in that library, and sub-meshes without a name take its first material, so a cube drawn with the `error` library shows the error texture. The libraries the model already uses can't be chosen, they're grayed out in the Inspector, and changing the model clears the override.

A `ModelComponent` holds its model's `Skeleton`, at rest until something poses it, and draws it in that pose, shadows and picking included: the renderer calls `Renderable::PrepareDraw` once a frame before any pass, where the component builds the skeleton's `SkeletonPose` for the draws. To play a clip, add an `AnimationComponent` to the same entity and set its name with `SetAnimation` or the Inspector's Animation dropdown, with `SetLoopAnimation` and `SetAnimationSpeed` (negative plays backwards). It moves the clip on by the frame time in `Update` and poses the `ModelComponent`'s skeleton. Without a `ModelComponent`, in either order in a level file, it does nothing until one is there.

Shaders are `.glsl` files holding both stages, each one after a `#type vertex` or `#type fragment` line. The default shader draws the material's color, texture and normal map, lit by the level's directional and point lights with metallic-roughness PBR. Color textures are turned from sRGB into linear values, lighting adds up in linear, and the result is tone mapped back to sRGB for the screen.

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
    Component --> RigidBodyComponent
    Component --> ColliderComponent

    CameraComponent -. registers with .-> Renderer
    ModelComponent -. registers with .-> Renderer
    AnimationComponent -. poses the skeleton of .-> ModelComponent
    RigidBodyComponent -. adds its body to .-> PhysicsWorld
    ColliderComponent -. shapes the body of .-> RigidBodyComponent
    ColliderComponent -. adds its shape to .-> PhysicsWorld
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
│       ├── components/    Cameras (FreeCameraComponent, OrbitCameraComponent), ModelComponent, AnimationComponent, RigidBodyComponent, ColliderComponent, lights (DirectionalLightComponent, PointLightComponent)
│       ├── core/          App, Session, logging, type aliases
│       ├── editor/        EditorShell, LevelEditor, EditorGizmo, EditorIcons, Inspector widgets, editor style, debug draw
│       ├── gfx/           Framebuffer, Model (the GPU resource), Material, Shader, Texture
│       │   ├── renderer/  Renderer and what it draws (Renderable, RenderCamera, RenderLight), its shadow map and pick buffer
│       │   └── model/     The model as an asset: ModelAsset, PolygonMesh and PolygonPrimitives (cube, UV sphere, cylinder), ModelData, Skeleton, animation, and in utils/ the ObjFile, FbxDocument and FbxFile formats
│       ├── math/          Vectors, matrices, quaternions, transforms, conversions between them, BoundingBox, BoundingBox2D and OrientedBoundingBox, rasterizer (ScreenProjection, DepthMap)
│       │   ├── geometry/  Polygon helpers (segment distance, barycentric weights, normals, convexity), closest points between shapes, overlap tests, which side of a plane or frustum a shape is on, raycasts, and bounding spheres and boxes around points
│       │   ├── shapes/    AxisAlignedBox, Ray, Segment, Plane, Sphere, OrientedBox, Capsule, Triangle, Frustum
│       │   ├── spatial/   Structures that find what is near what: StaticBvh and DynamicBvh, bounding volume hierarchies, and TriangleBvh, a mesh's triangles in a StaticBvh
│       │   └── topology/  Static classes with a shape's topology, like BoxTopology's edges and triangles
│       ├── physics/       PhysicsWorld, RigidBody, Collider, ColliderShape, CollisionMesh
│       │   └── contacts/  Where two shapes touch: ContactManifold, Polytope, and the functions for round shapes, flat ones (SAT) and meshes
│       ├── platform/      Window and Input
│       ├── scene/         Level, Entity, Component
│       └── system/        RTTI, EventDispatcher, Resource, ResourceManager, ResourceRef
├── gaia3_tests/           GoogleTest suite
├── labs/                  Apps that each show a part of the engine, one scene at a time
│   ├── _common/           What every lab shares: its windows, handles and shapes, and models with their sources in assets/models/README.md
│   ├── geometryLab/       The geometry library
│   └── physicsLab/        Contacts
├── samples/sandbox/       Sample app, and the reference for using the engine
├── tools/modelEditor/     Model Editor, its own editor built on EditorShell
├── vcpkg.json             Dependency manifest
└── CMakeSettings.json     Visual Studio configurations
```

## Current limits

- **Lighting:** up to 8 directional and point lights, with a flat ambient term. Only one directional light gets shadows, from a single shadow map over a fixed box, so they get blurrier as the box grows. Without reflections of the surroundings (image-based lighting), metals only shine where a light hits them. Cascaded shadows, point light shadows and image-based lighting are planned.
- **Materials:** only the lines listed in [Materials, shaders and textures](#materials-shaders-and-textures) are read from `.mtl` files.
- **Model formats:** OBJ and binary FBX, read and written. glTF and text FBX are planned. The Model Editor doesn't yet warn about unsaved changes when opening another model.
- **Animation:** clips play one at a time, without blending between them, and a clip's layers replace each other rather than blend. Only bones' positions, rotations and scales are animated. Bounding volumes and picking use the model at rest. Keys go into a clip's first layer; new clips and layers aren't made yet, and weighted slopes are read and edited as plain ones
- **Physics:** contacts are found, but bodies still pass through each other until the solver pushes them apart, which is next.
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

The editor font is [Cascadia Mono](https://github.com/microsoft/cascadia-code), included under the SIL Open Font License. See [`LICENSE_OFL.txt`](gaia3/assets/fonts/LICENSE_OFL.txt).

## License

gaia3 is released under the [MIT License](LICENSE). The font and the libraries above keep their own licenses.
