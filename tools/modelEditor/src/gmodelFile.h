#pragma once

#include "editableModelSource.h"

#include <core/system/resource.h>

#include <string_view>

// Note: A .gmodel in the project, for the ResourceManager to find. Loading it here does nothing, as only the Model Editor uses these files and
// reads them with GModelFile
class GModel : public Resource
{
	RTTI_DECLARE_RESOURCE( GModel )
public:
	explicit GModel( std::string_view path, ResourceState state = ResourceState::NotLoaded )
	    : Resource( path, state )
	{
	}
};

// The Model Editor's own file, like a .blend or a 3ds Max scene. It is the binary FBX document that FbxFile writes for the model, with one more
// node at the top, ModelEditor, for what FBX can't store and what only the editor uses:
//
//   ModelEditor: version (int32, 1)
//     Materials: the model's materials as .mtl text, as FBX only keeps their Phong values
//     MaterialLibraries: one string per library
//     NoDeform: the bones that don't deform (int32 each)
//     Mesh: its bone (int32), hidden (int32), then its primitive: shape (int32), size x y z, radius and depth
//           (doubles), segments and rings (int32), and the top's scale along X and Z (doubles), 1 when missing
//     Collider: the text of its .collider, only when it has shapes
//     Clips: the name of its .clips, which has the clips. A file saved before has them in the FBX document
//
// Each Mesh is found by its bone, as FBX keeps the order of the bones
class GModelFile
{
public:
	static bool Save( std::string_view path, const EditableModelSource& source );
	static bool Load( std::string_view path, EditableModelSource& outSource );
};
