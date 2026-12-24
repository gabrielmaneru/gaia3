#pragma once

#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/modelSource.h>

#include <string_view>

class ObjFile
{
public:
	// Note: Each object or group becomes a mesh on its own root bone. Objects with the same name are joined
	static bool Import( std::string_view path, ModelSource& outSource );

	static bool Import( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData );

	// Note: Each mesh is written where its bone puts it. Meshes with the same name become one when they are read back
	static bool Export( std::string_view path, const ModelSource& source );
};
