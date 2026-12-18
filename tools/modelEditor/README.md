# Model Editor

Builds and edits one model at a time: its polygons, materials, bones, weights and animation. It works like Blender, with the gizmo keys of Unity.

```bash
./out/build/x64-Debug/tools/modelEditor/modelEditor.exe
```

| Argument | Effect |
|---|---|
| `-project path` | Works on that assets folder, instead of the editor's own |
| `-extra path` | Also opens and writes files of that assets folder. It can be repeated |
| `-model name` | Opens that model at startup |
| `-frames N` | Closes after `N` frames |

## Files

| Format | Menu | What it keeps |
|---|---|---|
| `.gmodel` | **Load** and **Save** | Everything being edited. The game doesn't use it |
| `.fbx` | **Import** and **Export** | Meshes, materials, bones, skins and animation |
| `.obj` | **Import** and **Export** | Meshes and their materials |
| `.collider` | **Export** in the Collider tab | The model's collider for physics. Importing a model brings the one with its name |

Colliders are in a `colliders` folder and the rest in `models`, and everything goes by name. Saving keeps your work, and exporting makes the file the game loads.

### Assets folders

The editor opens files from its project, the labs, the sandbox and the engine, plus any folder given with `-extra`. **Load** and **Import** list them by folder.

A model remembers its folder, so **Save** and new materials go there. **Save As**, **Export** and the Collider tab have a **Folder** to write to another one. Exporting says which materials and textures the model needs and that folder doesn't have, as they aren't copied.

## The window

| Panel | What it shows |
|---|---|
| **Model** | The meshes, their sub-meshes and the bones. The eye hides a mesh |
| **Viewport** | The model, with the tools at its top left |
| **Inspector** | What is selected, its transform and what can be done with it |
| **Asset** | Tools for the whole model: units, pivot, smoothing, merging and cleaning up |
| **Collider** | The model's collider for physics |
| **Timeline** | The animation clips, their keys and curves |

A **mesh** is an object of the file. A **sub-mesh** is the part of it with one material.

## Two modes

`Tab` switches between them:

- **Object mode** selects whole meshes and bones, and moves them by their own transform.
- **Edit mode** selects inside the meshes, and moves their vertices. `1` to `4` pick vertices, edges, faces or sub-meshes.

## Modeling

**Add** makes a cube, a UV sphere or a cylinder. Its sizes can be changed in the Inspector until you edit its polygons.

The rest is in the Viewport's right-click menu:

| Mode | Tool | What it does |
|---|---|---|
| Edit | **Extrude Faces** | Pulls the faces out, together or one by one |
| Edit | **Subdivide** | Cuts the faces into even bands |
| Edit | **Merge**, **Weld** | Joins vertices at their center, or those in the same place |
| Object | **Join**, **Join and Weld** | Makes one mesh of several |
| Both | **Pivot** | Moves the point a mesh turns around |

**Edit** next to a material opens its colors, textures and PBR values. A `.mtl` library's material changes for every model that uses it.

## A collider for physics

Physics uses a simple solid instead of the model, with few corners and no hollows. One model can have several, its pieces. Make it in the **Collider** tab, which draws it over the model while it is open:

1. **Generate** makes it around the whole model, or only around the selected meshes.
2. **Corners** and **Fit** shape it. A fit of 0 is inside the model and 1 is around all of it.
3. **Export** writes the `.collider`. A `ColliderComponent` of type **Compound** takes its name.

**Open .collider**, at the top, puts an exported one back on the model to keep editing it. A model opens with the one of its same name by itself.

To refine it by hand:

| Tool | What it does |
|---|---|
| **Add where it sticks out most** | Adds a corner at the model's point farthest out of the collider, marked in red |
| **Add with a click** | Adds one where you click the model |
| Click a corner | Selects it, to move it with the gizmo or delete it |
| **Pinned** | Keeps a corner when the shape changes. The ones you add or move are pinned, in orange |
| **Add flat end** | Cuts one side flat, like the base of something that has to stand |

A model with hollows, like a table or a teapot's handle, fits better in pieces. They are in a list, and everything above is for the selected one:

| Tool | What it does |
|---|---|
| Click a piece, in the list or the Viewport | Selects it. The others are drawn fainter |
| **Add from the selected meshes** | Makes one more piece around them |
| **Cut with a plane** | Shows a plane to move and turn with the gizmo. **Cut** makes a piece from the model on each side |
| **Forget its cuts** | Makes the piece from all of its model again |
| **Density** | How heavy it is for its size next to the others, 0 for one that is only there to be touched |
| **Its own flags** | What this piece touches, instead of the `ColliderComponent`'s |

## Bones and weights

| Tool | What it does |
|---|---|
| **Add bone**, **Extrude Bone** | Makes a root bone, or one after the selected one |
| **Parent** | Puts meshes and bones under the last one picked: as they are, or skinned to bones with rigid or automatic weights |
| **Symmetrize Bones** | Mirrors bones named for a side, like `Arm.L` |
| **Bind to Bone** | Gives the selected vertices to one bone |
| **Weights**, over the Model panel's bones | Colors the meshes by how much the selected bone moves them |
| **Pose**, next to it | Moves the bones to test the weights, without changing the model |

With vertices selected, the Inspector lists the bones that move them and their weights.

## Animation

Pick a clip in the **Timeline** and press **Play**. **Rest** goes back to editing the model.

- **Key** saves the selected bone's place on the current frame. With **Auto Key** on, moving a bone does it for you.
- **Keys** shows the frames that have one, and they can be dragged.
- **Curves** shows the bone's values over time, where keys and their slopes can be dragged.

## Shortcuts

**Help > Shortcuts** has them all.

| Key | Action |
|---|---|
| Right drag, middle drag, wheel | Orbit, pan and zoom |
| `F` | Frame the model |
| `F1`, `F2`, `F3` | Front, right and top views, with `Ctrl` for the opposite one |
| `F4` | Orthographic or perspective |
| `Ctrl` + click | Add to the selection |
| Drag | Select what is inside a rectangle |
| `Alt+Z` | The rectangle also takes what is hidden |
| `A`, `Alt+A` | Select everything, or nothing |
| `Q`, `W`, `E`, `R` | Gizmo: none, move, turn, scale |
| `Delete` | Delete the selection |
| `Ctrl+Z`, `Ctrl+Y` | Undo and redo, the last 16 edits |
| `Ctrl+S` | Save |
