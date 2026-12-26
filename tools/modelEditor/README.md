# Model Editor

Builds and edits one model at a time: its polygons, materials, bones, weights, animation and collider. It works like Blender, with the gizmo keys of Unity.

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
| `.fbx` | **Import** and **Export** | Meshes, materials, bones and skins. The clips only with the **Clips** checkbox |
| `.skel` | The list of the **Skeleton** section | The names of the bones and which one each is under. Models can share one |
| `.clips` | The first list of the **Timeline** | The clips, for every model with that skeleton |
| `.obj` | **Import** and **Export** | Meshes and their materials |
| `.collider` | **Export .collider** in the Collider tab | The model's collider for physics. Importing a model brings the one with its name |

The files of a model go together: its `.gmodel`, its exported files, its skeleton and clips, its collider and its new materials. A model that isn't in an assets folder yet gets a folder there with its name, or the one you write, like `characters/robot/robot`. For a model in the shared `models` folder, the collider goes to `colliders` and the materials to `materials`.

Everything is found by name, in any folder. Saving keeps your work, and exporting makes the file the game loads. Both also write the `.skel` and the `.clips` when they changed.

### Which way a model looks

Models look to `-Z` in the engine, with their right at `+X`, and the **Front** view shows their face. Blender's characters and most downloaded ones come looking to `+Z`, so they show their back there. **Turn around** in the Asset panel turns the model with its bones, clips and collider. Import doesn't do it by itself, as a file doesn't say which way its model looks.

### Assets folders

The editor opens files from its project, the labs, the sandbox and the engine, plus any folder given with `-extra`. **Load** and **Import** list them by folder.

A model remembers its folder, so **Save** and new materials go there. **Save As**, **Export** and the Collider tab have a **Folder** to write to another one. Exporting says which materials and textures the model needs and that folder doesn't have, as they aren't copied.

## The window

| Panel | What it shows |
|---|---|
| **Model** | The meshes, their sub-meshes and the bones. The eye hides a mesh |
| **Viewport** | The model, with the tools at its top left |
| **Inspector** | What is selected, its transform and what can be done with it |
| **Asset** | Tools for the whole model: units, pivot, front, smoothing, merging and cleaning up |
| **Collider** | The model's collider for physics |
| **Timeline** | The animation clips, their keys and curves |
| **Statistics** | How much the model has of everything |

A **mesh** is an object of the file. A **sub-mesh** is the part of it with one material.

## Two modes

`Tab` switches between them:

- **Object mode** selects whole meshes and bones, and moves them by their own transform.
- **Edit mode** selects inside the meshes, and moves their vertices. `1` to `4` pick vertices, edges, faces or sub-meshes.

## Modeling

**Add** makes a cube, a UV sphere, a cylinder or a capsule. Its sizes can be changed in the Inspector until you edit its polygons. All but the sphere can have a top smaller or larger than the bottom, for shapes like a cone or a limb.

The rest is in the Viewport's right-click menu:

| Mode | Tool | What it does |
|---|---|---|
| Edit | **Extrude Faces** | Pulls the faces out, together or one by one |
| Edit | **Subdivide** | Cuts the faces into even bands |
| Edit | **Merge at Center**, **Merge Collapse**, **Weld** | Joins vertices at their center, each linked group at its own, or those in the same place |
| Object | **Join**, **Join and Weld** | Makes one mesh of several |
| Both | **Pivot** | Moves the point a mesh turns around |

**Edit** next to a material opens its colors, textures and PBR values. A `.mtl` library's material changes for every model that uses it.

## A collider for physics

Physics uses a simple solid instead of the model, with few corners and no hollows. One model can have several shapes. Make it in the **Collider** tab, which draws it over the model while it is open:

1. **Generate from the model** makes it around all of it, and **Generate from the selected meshes** only around those.
2. **Corners** and **Fit** shape it. A fit of 0 is inside the model and 1 is around all of it.
3. **Export .collider** writes it. A `PhysicsComponent` with the shape **Compound** takes its name.

**Open .collider**, at the top, puts an exported one back on the model to keep editing it. A model opens with the one of its same name by itself.

To refine it by hand:

| Tool | What it does |
|---|---|
| **Add where it sticks out most** | Adds a corner at the model's point farthest out of the collider, marked in red |
| **Add with a click** | Adds one where you click the model |
| Click a corner | Selects it, to move it with the gizmo or delete it |
| **Pinned** | Keeps a corner when the shape changes. The ones you add or move are pinned, in orange |
| **Add flat end** | Cuts one side flat, like the base of something that has to stand |

A model with hollows, like a table or a teapot's handle, fits better in several shapes. They are in a list, and everything above is for the selected one:

| Tool | What it does |
|---|---|
| Click a shape, in the list or the Viewport | Selects it. The others are drawn fainter |
| **Add shape** | Makes one more around the selected meshes |
| **Type** | Changes it for a sphere, a box, a capsule or a cylinder of its size, which cost less than a hull. The gizmo moves them |
| **Cut with a plane** | Shows a plane to move and turn with the gizmo. **Cut** makes a shape from the model on each side |
| **Forget its cuts** | Makes the shape from all of its model again |
| **Density** | How heavy it is for its size next to the others, 0 for one that is only there to be touched |
| **Its own flags** | What this shape touches, instead of the `PhysicsComponent`'s |

### Parts that move

A door or a ragdoll has several **bodies**. Each one moves on its own with all its shapes, and **joints** hold them together. In the game a `PhysicsComponent` with the collider has them all.

| Tool | What it does |
|---|---|
| **Add body** | Makes one around the selected meshes |
| **Bodies from bones** | Makes one for each selected bone, with a capsule around what it moves |
| Drag a shape to another body | Moves it there |
| **Bone** | What the body moves of the model. It warns about meshes that would stay behind |
| **Move up**, **Move down** | Changes its number, which is how the game knows it. Body 0 is the main one, which the entity goes with |
| **Add joint** | Holds the selected body to the first one |
| **Joints from bones** | Joins each body to the one of the nearest bone above it, to start from |

Click a joint, in the list or the Viewport, to move it with the gizmo and change its limits:

| Type | What it does |
|---|---|
| **Ball** | Leans any way inside a cone, like a shoulder |
| **Hinge** | Turns around one axis, like a knee or a door. It can have a motor |
| **Spring** | Holds two points at a distance |

**Bend it** moves the model as far as the joint lets it, without changing it.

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

The clips are in a `.clips` file, for a skeleton. The first list of the **Timeline** has the ones for the skeleton of the model, and **New...** makes another one, empty or with a copy of the clips. The disk next to it saves only the clips.

Pick a clip in the **Timeline** and press **Play**. **Rest** goes back to editing the model. The buttons next to the list make a new clip, duplicate the one that is shown, rename it and delete it. Two clips can't have the same name, as levels find them by it.

- **Key** saves the selected bone's place on the current frame. With **Auto Key** on, moving a bone does it for you.
- **Keys** shows the frames that have one, and they can be dragged.
- **Curves** shows the bone's values over time, where keys and their slopes can be dragged. **Insert Key** adds one without changing the curve.
- **Marks** names moments of the clip, which a state machine can wait for. **Add Mark** makes one on the current frame. Drag it to move it.
- **Ground speed**, also in Marks, is how fast an entity has to go for the feet to stay in place, in m/s.
- **Find Steps** fills in both for a clip that walks or runs: pick its two feet, and it marks where they pass each other as `feetTogether`. It gives an error for one that doesn't.
- **Match Ends** makes a loop: the clip ends as it starts, at the same speed, so it doesn't stop there.

### Sharing a skeleton

Models with the same `.skel` can use the same clips. Only the names of the bones and which one each is under have to be the same, so a tall and a short character can share it. At rest their bones have to point the same way, as the clips turn them from there. The list of the **Skeleton** section chooses it, and has a `*` when its bones changed here.

- It has the joints that every model needs. A mesh, a group or a sword in a hand isn't in it. A model without joints gives all its bones.
- A model can have more bones, like the ones of a cape. The list shows them as **own bone**. The clips don't move them, so they follow the bone above them.
- A saved skeleton is locked. Renaming or deleting one of its bones, or putting it under another one, opens a window that says what would change and which other models and clips use it. **Edit skeleton** unlocks it.
- While it is locked, a new bone is an own bone. While it isn't, the new bone goes to the skeleton. **In skeleton**, in the Inspector of a bone, changes it.
- After the skeleton changes, open and save the other models that use it. They get the new bones, which go where the bone above them is and move nothing, and the new parents. A bone that was deleted stays as an own bone. One that was renamed stays too, with its skin, next to the new one, so that has to be fixed by hand.

### Clips of another program

Importing an `.fbx` with clips adds the new ones to the `.clips` of the model. One that has the name of another stays out, with a warning if it isn't the same. To replace it, delete the old one, save and import again. To take the clips to another program, use **Clips** in **Export**, which is off as the game doesn't need them there. An `.fbx` doesn't have their marks nor their ground speeds.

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
