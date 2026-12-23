#pragma once

#include "editableModelSource.h"

#include <core/system/resource.h>

#include <string_view>

// Note: A .gmodel of the project, found by the ResourceManager beside the models. Only the Model Editor registers it,
// and reads it with GModelFile, so loading it here does nothing
class GModel : public Resource
{
	RTTI_DECLARE_RESOURCE( GModel )
public:
	explicit GModel( std::string_view path, ResourceState state = ResourceState::NotLoaded )
	    : Resource( path, state )
	{
	}
};

// The Model Editor's own file, .gmodel, like a Blender .blend or a 3ds Max scene: the binary FBX document FbxFile writes
// for the model, with one more top-level node, ModelEditor, for what FBX can't hold or only the editor keeps:
//
//   ModelEditor: version (int32, 1)
//     Materials: the model's materials as .mtl text, FBX keeps only their Phong part
//     MaterialLibraries: one string per library
//     NoDeform: the bones that don't deform (int32 each)
//     Mesh: its bone (int32), hidden (int32), then its primitive: shape (int32), size x y z, radius and depth
//           (doubles), segments and rings (int32)
//     Collider: what its .collider would have, left out without shapes
//
// Meshes are matched by bone, FBX keeps the bones' order
class GModelFile
{
public:
	static bool Save( std::string_view path, const EditableModelSource& source );
	static bool Load( std::string_view path, EditableModelSource& outSource );
};
