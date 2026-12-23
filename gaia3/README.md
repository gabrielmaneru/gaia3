# Engine guide

How the engine is organized and what its assets look like. To build and run it, see the [main README](../README.md).

- [How it fits together](#how-it-fits-together)
- [Components](#components)
- [Resources](#resources)
- [Materials](#materials)
- [Shaders](#shaders)
- [Textures](#textures)
- [Conventions](#conventions)
- [Logging](#logging)
- [Folders](#folders)

## How it fits together

```mermaid
graph TD
    App --> Window
    App --> Renderer
    App --> Session
    App -. optional .-> EditorShell
    EditorShell --> LevelEditor

    Session --> ResourceManager
    Session --> Level
    ResourceManager --> Resources[Model, Material, Shader, Texture, Level]

    Level --> Entity
    Level --> PhysicsWorld
    Entity --> Component
```

- `App` owns the window, the renderer and the session, and runs the frame.
- `Session` holds the open level and whether it is stopped, playing or paused.
- `EditorShell` is the base of every editor: ImGui, the menu bar, the viewport and the gizmo. `LevelEditor` is the default, and an app gives its own with `AppConfig::createEditorFn`, which picks its menus in `DrawMenus`.

## Components

An entity has one component of each type, and only one light, one camera and one `PhysicsComponent` whatever their types.

| Component | What it does |
|---|---|
| `ModelComponent` | Draws a model, with an optional material override |
| `AnimationComponent` | Plays a clip on the entity's model, looping or once, at any speed |
| `FreeCameraComponent`, `OrbitCameraComponent` | The camera, flying or around a target |
| `DirectionalLightComponent`, `PointLightComponent` | Lights. A directional one can cast shadows |
| `PhysicsComponent` | Makes the entity solid: static, what never moves, kinematic, or dynamic, which can have its rotation around X, Y or Z locked, like a character that stays upright. Its shape is a sphere, a box, a capsule, a cylinder, a model's triangles for what is static, or a compound, the solid shapes of a `.collider` made around a model in the [Model Editor](../tools/modelEditor/README.md#a-collider-for-physics). It can be moved and turned from its entity. Also its friction, its rolling friction, that slows down what rolls or spins, its restitution, and which types it resolves, detects or ignores |

To write one, override what it needs:

| Function | When it runs |
|---|---|
| `OnAddComponent`, `OnRemoveComponent` | It joins or leaves its entity |
| `Update( deltaTime )` | Each frame while the game plays |
| `Editor_Update( deltaTime )` | Each frame while the game is stopped or paused |
| `Editor_OnPropertyChanged` | One of its properties was edited |
| `Editor_DrawInspector` | Draws its own Inspector, with the `Inspector::Edit...` widgets |

What only the editor uses, and a game never needs, starts with `Editor_`.

Components listen to their entity's events, which are plain structs:

```cpp
Subscribe( GetOwner(), &MyComponent::OnTransformChanged );
```

`CollisionFlags` say what a collider does with each type it meets: resolve it, only detect it, or ignore it. The weaker response of the two counts, and when that is to detect, both entities get `CollisionStarted` and `CollisionEnded`, with the other one's id. `Entity::QueueEvent` sends an event once the frame's physics is done, for what one entity tells another.

Ask the level's physics what is around with `Raycast` and `Overlap`:

```cpp
QueryHit hit;
if( GetOwner()->GetLevel()->GetPhysicsWorld().Raycast( ray, 50.0f, hit ) )
{
	Entity* entity = Entity::FromCollider( hit.collider );
}
```

## Resources

Each type has its own folder in the assets: `colliders/`, `levels/`, `models/`, `materials/`, `shaders/` and `textures/`. Resources are found by name, so `models/cube.obj` is `cube`, and an app's replace the engine's with the same name.

An app can also read other assets folders, with `AppConfig::extraPaths`. They replace the engine's, and the app's own replace theirs. Saving always writes to the app's own.

A component keeps one as a `ResourceRef<Model>`, which saves its name and shows a dropdown in the Inspector.

The engine has these models, one unit across: `cube`, `tetrahedron`, `octahedron`, `icosahedron`, `dodecahedron`, `plane`, `quad` and `triangle`.

A new type declares its folder and file extensions:

```cpp
RTTI_DEFINE_RESOURCE( Level,
                      RTTI_RESOURCE_FOLDER( "levels" ),
                      RTTI_RESOURCE_EXTENSIONS( ".lvl" ),
                      RTTI_PROPERTY( m_Entities ) )
```

## Materials

Standard `.mtl` files, each a library with one material per `newmtl`:

```text
newmtl floor
Kd 1.0 1.0 1.0
map_Kd floor.png
Pr 0.8
```

| Line | Meaning |
|---|---|
| `Kd`, `map_Kd` | Color and its texture, multiplied |
| `map_d` | Cut-out mask, pixels under half aren't drawn |
| `map_Bump`, `bump`, `norm` | Normal map |
| `Pr`, `map_Pr` | Roughness and its texture |
| `Pm`, `map_Pm` | Metallic and its texture |
| `Ke`, `map_Ke` | Emissive color and its texture |
| `Ns` | Shininess, turned into roughness when there is no `Pr` |
| `shader` | Shader to draw with, `default` when left out. Only in gaia3 |
| `two_sided` | Draws both sides of each face. Only in gaia3 |

A model takes its materials from the libraries its `mtllib` lines name. A part without a material uses `default`, and one whose material is missing draws with the `error` texture.

## Shaders

A `.glsl` file holds both stages, after a `#type vertex` and a `#type fragment` line. Shared code goes in `.glsli` files, added with `#include "pbr.glsli"`, and an app can replace them like any resource.

## Textures

BMP, PNG, JPEG and TGA. An optional `.meta` file next to one, like `error.bmp.meta`, changes how it is read:

```json
{ "filter": "nearest", "wrap": "repeat", "mipmaps": true }
```

| Setting | Values |
|---|---|
| `filter` | `nearest` or `linear` |
| `wrap` | `repeat`, `mirror` or `clamp` |
| `mipmaps` | `true` or `false` |
| `flipGreen` | `true` for a DirectX normal map, as the engine reads them the OpenGL way |

## Conventions

| Topic | Convention |
|---|---|
| Up, front and right | `+Y`, `-Z` and `+X`, for the world and for every model, camera and light |
| Matrices | Column-major, `a * b` applies `b` first |
| Quaternions | Hamilton product |
| Euler angles | Degrees, applied in the order Z, X, Y |
| Colors | Textures in sRGB, lighting in linear |

## Logging

| Macro | Used for |
|---|---|
| `GAIA_INFO` | Progress and environment details |
| `GAIA_WARN` | Something was wrong, but a result was still accepted |
| `GAIA_ERROR` | An operation failed and returned false, the engine continues |
| `GAIA_ASSERT` | Execution stops in every build, with a breakpoint first in Debug |

## Folders

```text
src/
├── app/               What an app is made of, includes the core. App is here
│   ├── components/    The components above
│   ├── editor/        EditorShell, LevelEditor, gizmo, Inspector widgets
│   └── scene/         Session, Level, Entity, Component
└── core/              What it is built on
    ├── animation/     Poses a skeleton from a clip
    ├── editor/        Debug shapes, for anything to draw itself
    ├── gfx/           Model, Material, Shader, Texture, Framebuffer
    │   └── renderer/  Renderer, shadow map and picking
    ├── math/          Vectors, matrices, quaternions, transforms, bounding boxes
    │   ├── geometry/  Closest points, overlaps, raycasts, bounding volumes
    │   ├── shapes/    Sphere, OrientedBox, Capsule, Triangle and the rest
    │   ├── spatial/   Bounding volume hierarchies
    │   └── topology/  The edges and faces of shapes
    ├── model/         What a model is: ModelSource, its skeleton, clips and materials
    │   └── formats/   The OBJ, FBX and MTL files
    ├── physics/       PhysicsWorld, PhysicsActor, RigidBody, Collider
    │   ├── contacts/  Where two shapes touch
    │   └── solver/    Moves the bodies and keeps them apart
    ├── platform/      Window and input
    ├── system/        Types, reflection, events, resources, logging, time
    └── utils/         Text, containers, colors
```
