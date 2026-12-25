# Engine guide

How the engine is organized and what its assets look like. To build and run it, see the [main README](../README.md).

- [How it fits together](#how-it-fits-together)
- [Components](#components)
- [Physics](#physics)
- [Resources](#resources)
- [Models](#models)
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
    ResourceManager --> Resources[Level, Model, Material, Shader, Texture, ColliderAsset]

    Level --> Entity
    Level --> PhysicsWorld
    Entity --> Component
    PhysicsWorld --> PhysicsActor
    PhysicsActor --> RigidBody
```

- `App` owns the window, the renderer and the session, and runs the frame.
- `Session` holds the open level and whether it is stopped, playing or paused.
- `PhysicsWorld` has a `PhysicsActor` for each entity with a `PhysicsComponent`, with one body or several held by joints.
- `EditorShell` is the base of every editor: ImGui, the menu bar, the viewport and the gizmo. `LevelEditor` is the default, and an app gives its own with `AppConfig::createEditorFn`, which picks its menus in `DrawMenus`.

## Components

An entity has one component of each type, and only one light, one camera and one `PhysicsComponent` whatever their types.

| Component | What it does |
|---|---|
| `ModelComponent` | Draws a model, with an optional material override. The other components ask it for the model |
| `AnimationComponent` | Plays a clip of the entity's model, looping or once, at any speed and from any moment. **Fade** is how many seconds it takes to change to another clip, and 0 jumps. From code it can also play a `BlendSpace`, which mixes the clips of standing, walking and running by speed, and a layer: another clip on one bone and everything under it, such as waving while walking |
| `FreeCameraComponent`, `OrbitCameraComponent` | The camera, flying or around a target |
| `DirectionalLightComponent`, `PointLightComponent` | Lights. A directional one can cast shadows |
| `PhysicsComponent` | Makes the entity solid, see [Physics](#physics) |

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

`Entity::QueueEvent` sends an event once the frame's physics is done, for what one entity tells another.

## Physics

A `PhysicsComponent` makes its entity solid.

| Type | How it moves |
|---|---|
| Static | Never, like a floor or a wall |
| Kinematic | Only at the speed it is given, and nothing pushes it |
| Dynamic | By gravity, forces and what it touches |

| Shape | What it is |
|---|---|
| Sphere, Box, Capsule, Cylinder | A simple solid of a given size |
| Mesh | The triangles of the entity's model, for what is Static |
| Compound | The solids of a `.collider`, made around a model in the [Model Editor](../tools/modelEditor/README.md#a-collider-for-physics) |

The shape can be moved and turned from its entity, and grows with the entity's scale. The rest of its settings:

| Setting | What it does |
|---|---|
| Friction, restitution | How much it holds and how much it bounces |
| Rolling friction | Slows down what rolls or spins in place |
| Mass | Of the whole thing, whatever its size |
| Locked rotation | Around X, Y or Z, like a character that stays upright |
| Can sleep | Bodies at rest aren't simulated until something wakes them |
| Self collides | Whether its bodies push each other, when it has several |
| Collision flags | What it is, and what it does with each type it meets |

A `.collider` can have several bodies held by ball, hinge and spring joints, like a door or a ragdoll. The entity goes with the first body, and the bones of its model with the body of each one. An `AnimationComponent` on the same entity isn't seen meanwhile.

Joints between different entities are made from code, with `PhysicsActor::AddJoint` or `AddChild` on what `Entity::GetActor` returns.

### Who touches whom

`CollisionFlags` say what a collider does with each type it meets: resolve it, only detect it, or ignore it. The weaker response of the two counts. When that is to detect, both entities get `CollisionStarted` and `CollisionEnded`, with the other one's id.

### Asking the world

The level's physics says what is around with `Raycast` and `Overlap`:

```cpp
QueryHit hit;
if( GetOwner()->GetLevel()->GetPhysicsWorld().Raycast( ray, 50.0f, hit ) )
{
	Entity* entity = Entity::FromActor( hit.actor );
}
```

## Resources

| Type | Shared folder | Files |
|---|---|---|
| `Level` | `levels/` | `.lvl` |
| `Model` | `models/` | `.obj`, `.fbx` |
| `Material` | `materials/` | `.mtl` |
| `ColliderAsset` | `colliders/` | `.collider` |
| `Shader`, `ShaderInclude` | `shaders/` | `.glsl`, `.glsli` |
| `Texture` | `textures/` | `.bmp`, `.png`, `.jpg`, `.jpeg`, `.tga` |

What belongs to one thing goes together in its own folder, and what many things share goes in the folder of its type:

```text
assets/
├── characters/humanoid/    humanoid.fbx and humanoid.collider
├── models/                 cube.obj, sphere.obj...
└── materials/, shaders/, textures/...
```

A resource is found by the name of its file, in any folder, so both `humanoid` and `cube` are enough, and moving a file doesn't break a level. Each type has its own names. An app's resources replace the engine's with the same name.

When two files of a type have the same name in one assets folder, the first by path keeps it. The other is found by its path, like `props/crate/wood.png`, and the log warns about it.

An app can also read other assets folders, with `AppConfig::extraPaths`. They replace the engine's, and the app's own replace theirs. Saving always writes to the app's own.

A component keeps one as a `ResourceRef<Model>`, which saves its name and shows a dropdown in the Inspector.

A new type declares its shared folder and its file extensions:

```cpp
RTTI_DEFINE_RESOURCE( Level,
                      RTTI_RESOURCE_FOLDER( "levels" ),
                      RTTI_RESOURCE_EXTENSIONS( ".lvl" ),
                      RTTI_PROPERTY( m_Entities ) )
```

## Models

The game reads `.obj` and binary `.fbx` files. A model has its meshes, and from an `.fbx` also its bones, skins, animation clips and materials.

The engine has these:

| Model | Size |
|---|---|
| `cube`, `sphere`, `tetrahedron`, `octahedron`, `icosahedron`, `dodecahedron` | 1 across |
| `plane`, `quad`, `triangle` | 1 across, `plane` lying and the other two standing |
| `capsule`, `cylinder` | 1 across and 2 tall |
| `bone` | 1 long, how the Model Editor draws a bone |
| `humanoid` | 1.8 tall, see below |

### The humanoid

The engine's default character, in `characters/humanoid`: a low-poly mannequin that looks to `-Z`, made of simple shapes. Its limbs are tapered capsules, the rest is tapered boxes and prisms, and there are balls at the joints. It is one skinned mesh with 17 bones, named like `UpperArm.L` and `Foot.R`, and each part follows only one of them. Its materials are `Body`, `Limbs` and `Joints`.

`humanoid.collider` has a body for each bone except the toes, and 14 joints between them: hinges at the knees and elbows, and balls at the others. An entity with the model and a Dynamic `PhysicsComponent` with that collider is a ragdoll.

Its clips play in place, and all but `jump` and `land` are loops:

| Clip | Length | What it does |
|---|---|---|
| `tpose` | 1 s | Stands with its arms straight out to the sides |
| `idle` | 4 s | Stands and breathes |
| `walk` | 1 s | Walks, for an entity that moves at 1.4 m/s |
| `jog` | 0.8 s | Jogs, for one that moves at 2.5 m/s |
| `run` | 0.67 s | Runs, for one that moves at 4 m/s |
| `jump` | 0.4 s | Leaves the ground at once, and ends in the pose of `fall` |
| `fall` | 1 s | Is in the air with the arms out |
| `land` | 0.33 s | Bends the knees and gets up to the pose of `idle` |
| `wave` | 2 s | Stands and waves with the right hand |

In `walk`, `jog` and `run` the left foot lands at the start, and the right one half way. In `jump` and `fall` the entity goes up and down, not the clip. The joints stay inside the limits of the ragdoll.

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

An `.obj` takes its materials from the libraries its `mtllib` lines name, and an `.fbx` has its own. A part without a material uses `default`, and one whose material is missing draws with the `error` texture.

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
    ├── animation/     Poses a skeleton from a clip, or from several that fade, mix by speed or play on some bones
    ├── editor/        Debug shapes, for anything to draw itself
    ├── gfx/           Model, Material, Shader, Texture, Framebuffer
    │   └── renderer/  Renderer, draw list, shadow map and picking
    ├── math/          Vectors, matrices, quaternions, transforms and bounding boxes
    │   ├── geometry/  Closest points, overlaps, raycasts, bounding volumes
    │   ├── shapes/    Sphere, OrientedBox, Capsule, Triangle and the rest
    │   ├── spatial/   Bounding volume hierarchies
    │   └── topology/  The edges and faces of shapes
    ├── model/         What a model is: ModelSource, its skeleton, clips and materials
    │   └── formats/   The OBJ, FBX and MTL files
    ├── physics/       PhysicsWorld, PhysicsActor, RigidBody, ColliderAsset
    │   ├── collider/  Sphere, box, capsule, cylinder, hull, mesh and compound
    │   ├── contacts/  Where two colliders touch
    │   ├── joints/    Ball, hinge and spring
    │   ├── shapes/    The hulls and triangles that colliders are made of
    │   └── solver/    Moves the bodies, keeps them apart and holds the joints
    ├── platform/      Window and input
    ├── system/        Types, reflection, events, resources, logging, time
    └── utils/         Text, containers, colors
```
