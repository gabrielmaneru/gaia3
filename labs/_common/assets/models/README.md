# Lab models

Models shared by the labs, for testing geometry and rendering on meshes larger than the engine's primitives. Each is an OBJ with one object, Y up and facing +Z, with normals and no UVs or materials. The colliders in `../colliders` are made from them with the Model Editor, `*_hull.collider` is one hull around the model and `*_comp.collider` has it cut in pieces. So what follows applies to them too.

| File | Triangles | Source |
|---|---|---|
| `bunny.obj` | 69,451 | Stanford Bunny, `bun_zipper.ply` |
| `dragon.obj` | 201,031 | Stanford Dragon, `dragon_vrip_res2.ply` |
| `suzanne.obj` | 15,744 | Blender's Suzanne |
| `teapot.obj` | 6,320 | The Utah teapot, from Blender |

## Stanford Bunny and Dragon

From the [Stanford 3D Scanning Repository](https://graphics.stanford.edu/data/3Dscanrep/), Stanford University Computer Graphics Laboratory. The repository asks that its models be credited to it, allows redistributing them for free, and doesn't allow commercial use or use in a product for sale without its permission.

Changes: imported into Blender, scaled by 10, moved to the origin, smooth shaded and exported as OBJ. A little over a thousand of the dragon's faces, ones with no area, were dropped by the import.

## Suzanne

Blender's monkey head, made with Add > Mesh > Monkey in [Blender](https://www.blender.org/), subdivided twice and exported without its UVs. A model made in Blender belongs to whoever makes it.

## Teapot

The Utah teapot, modeled by Martin Newell in 1975 and widely shared since. Made with Teapot+ from Blender's Extra Mesh Objects extension.
