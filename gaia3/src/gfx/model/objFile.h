#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>

#include <string_view>

class ObjFile
{
public:
	// Note: Each object or group becomes a root node, repeated names join the earlier object
	static bool Import( std::string_view path, ModelAsset& outAsset );

	static bool Import( std::string_view path, ModelData& outData );

	// Note: Each geometry is written where its node places it, two nodes with the same name come back as one
	static bool Export( std::string_view path, const ModelAsset& asset );
};
