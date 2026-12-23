#pragma once

#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/modelSource.h>

#include <string_view>

class ObjFile
{
public:
	// Note: Each object or group becomes a mesh on a root bone of its own, repeated names join the earlier object
	static bool Import( std::string_view path, ModelSource& outSource );

	static bool Import( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData );

	// Note: Each mesh is written where its bone places it, two meshes with the same name come back as one
	static bool Export( std::string_view path, const ModelSource& source );
};
