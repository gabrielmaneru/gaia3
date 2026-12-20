# Lab models

Models shared by the labs, for testing geometry and rendering on meshes larger than the engine's primitives. All but the humanoid are an OBJ with one object, Y up and facing -Z, the engine's front, with normals and no UVs or materials. The colliders in `../colliders` of the first four are made from them with the Model Editor, `*_hull.collider` is one hull around the model and `*_comp.collider` has it cut in several shapes. So what follows applies to them too.

| File | Triangles | Source |
|---|---|---|
| `bunny.obj` | 69,451 | Stanford Bunny, `bun_zipper.ply` |
| `dragon.obj` | 201,031 | Stanford Dragon, `dragon_vrip_res2.ply` |
| `suzanne.obj` | 15,744 | Blender's Suzanne |
| `teapot.obj` | 6,320 | The Utah teapot, from Blender |
| `table.obj` | 60 | Made for gaia3 |
| `corner.obj` | 24 | Made for gaia3 |
| `dumbbell.obj` | 2,044 | Made for gaia3 |
| `hammer.obj` | 136 | Made for gaia3 |
| `humanoid.fbx` | 2,436 | Made for gaia3 |

## Stanford Bunny and Dragon

From the [Stanford 3D Scanning Repository](https://graphics.stanford.edu/data/3Dscanrep/), Stanford University Computer Graphics Laboratory. The repository asks that its models be credited to it, allows redistributing them for free, and doesn't allow commercial use or use in a product for sale without its permission.

Changes: imported into Blender, scaled by 10, moved to the origin, smooth shaded, exported as OBJ and turned to face -Z. A little over a thousand of the dragon's faces, ones with no area, were dropped by the import.

## Suzanne

Blender's monkey head, made with Add > Mesh > Monkey in [Blender](https://www.blender.org/), subdivided twice, exported without its UVs and turned to face -Z. A model made in Blender belongs to whoever makes it.

## Teapot

The Utah teapot, modeled by Martin Newell in 1975 and widely shared since. Made with Teapot+ from Blender's Extra Mesh Objects extension.

## Table, corner, dumbbell and hammer

Made of the same boxes, spheres and cylinders as the `.collider` of the same name, to try colliders of several shapes with. They also have UVs.

## Humanoid

A person of 1.8 m made of boxes and capsules, Y up and facing -Z, to try skeletons and ragdolls with. It is one skinned mesh with two materials, and each part of it follows only one bone.

`../colliders/humanoid.collider` has its ragdoll: a body for each of its 15 bones and 14 joints between them, hinges at the knees and elbows and balls at the others. Both can be edited in the Model Editor, which finds the bones again by their names. An entity with the model and a Dynamic `PhysicsComponent` that has the collider is a ragdoll.
