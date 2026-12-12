# Model Editor

Builds and edits one model at a time: its polygons, materials, bones, weights and animation. It works like Blender, with the gizmo keys of Unity.

```bash
./out/build/x64-Debug/tools/modelEditor/modelEditor.exe
```

| Argument | Effect |
|---|---|
| `-project path` | Works on that assets folder, instead of the editor's own |
| `-model name` | Opens that model at startup |
| `-frames N` | Closes after `N` frames |

## Files

| Format | Menu | What it keeps |
|---|---|---|
| `.gmodel` | **Load** and **Save** | Everything being edited. The game doesn't use it |
| `.fbx` | **Import** and **Export** | Meshes, materials, bones, skins and animation |
| `.obj` | **Import** and **Export** | Meshes and their materials |

Everything is in the project's `models` folder and goes by name. Saving keeps your work, and exporting makes the file the game loads.

## The window

| Panel | What it shows |
|---|---|
| **Model** | The meshes, their sub-meshes and the bones. The eye hides a mesh |
| **Viewport** | The model, with the tools at its top left |
| **Inspector** | What is selected, its transform and what can be done with it |
| **Asset** | Tools for the whole model: units, pivot, smoothing, merging and cleaning up |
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
