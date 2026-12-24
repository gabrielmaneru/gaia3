# Lab models

What the labs show and test with, beside the engine's own simple shapes. The sandbox and the Model Editor find them too. All of them have Y up and face -Z, the engine's front.

| File | Triangles | UVs | Source |
|---|---|---|---|
| `bunny.obj` | 69,451 | No | Stanford Bunny, `bun_zipper.ply` |
| `dragon.obj` | 201,031 | No | Stanford Dragon, `dragon_vrip_res2.ply` |
| `bunny_low.obj`, `dragon_low.obj` | 2,999 and 4,000 | No | Made from the two above |
| `suzanne.obj` | 15,744 | No | Blender's Suzanne |
| `teapot.obj` | 6,320 | No | The Utah teapot, from Blender |
| `table.obj` | 60 | Yes | Made for gaia3 |
| `corner.obj` | 24 | Yes | Made for gaia3 |
| `dumbbell.obj` | 2,044 | Yes | Made for gaia3 |
| `hammer.obj` | 136 | Yes | Made for gaia3 |
| `terrain.obj` | 8,192 | No | Made for gaia3 |
| `humanoid.fbx` | 2,436 | – | Made for gaia3 |

Each `.obj` is one object with normals and without materials.

## Colliders

Those in `../colliders` can be opened and changed in the Model Editor. The hulls are made from the models, so what follows about where these come from applies to them too.

| File | What it has |
|---|---|
| `bunny_hull`, `dragon_hull`, `suzanne_hull`, `teapot_hull` | One hull around the model |
| `bunny_comp`, `suzanne_comp`, `teapot_comp` | The model cut in five or six hulls |
| `table`, `corner`, `dumbbell`, `hammer` | The same boxes, spheres and cylinders the model is made of |
| `humanoid` | A ragdoll, see [Humanoid](#humanoid) |

## Stanford Bunny and Dragon

From the [Stanford 3D Scanning Repository](https://graphics.stanford.edu/data/3Dscanrep/), Stanford University Computer Graphics Laboratory. The repository asks that its models be credited to it, allows redistributing them for free, and doesn't allow commercial use or use in a product for sale without its permission.

Changes: imported into Blender, scaled by 10, moved to the origin, smooth shaded, exported as OBJ and turned to face -Z. A little over a thousand of the dragon's faces, ones with no area, were dropped by the import.

`bunny_low.obj` and `dragon_low.obj` are the same models with fewer triangles, made by joining the edges that change the shape the least. The Physics Lab uses them for its small bodies.

## Suzanne

Blender's monkey head, made with Add > Mesh > Monkey in [Blender](https://www.blender.org/), subdivided twice, exported without its UVs and turned to face -Z. A model made in Blender belongs to whoever makes it.

## Teapot

The Utah teapot, modeled by Martin Newell in 1975 and widely shared since. Made with Teapot+ from Blender's Extra Mesh Objects extension.

## Terrain

Hills of 16 by 16 m, a square of 64 by 64 cells with its height from a few smooth bumps. Its edges go up, so what rolls on it stays inside.

## Humanoid

A person of 1.8 m made of boxes and capsules. It is one skinned mesh with two materials and 15 bones, and each part of it follows only one of them. It has no animation clips.

`humanoid.collider` has a body for each bone and 14 joints between them: hinges at the knees and elbows, and balls at the others. An entity with the model and a Dynamic `PhysicsComponent` with that collider is a ragdoll.
