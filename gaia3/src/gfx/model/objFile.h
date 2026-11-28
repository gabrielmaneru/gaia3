#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>

#include <string_view>

// Note: Reads and writes Wavefront .obj files. Reading gives a ModelAsset for editing or ModelData for drawing, Model is
// the resource that owns the drawing result. Writing takes a ModelAsset, and what is written reads back the same.
// Materials stay in their .mtl files, the model only names them
class ObjFile
{
public:
	// Note: Keeps the file as it is: positions, UVs and normals as listed, and every face as one polygon. Each object or
	// group (o, g) becomes a root node with a geometry of its own, holding the positions, UVs and normals its faces use
	// in file order. Repeated names join the earlier object, and mtllib names are kept in materialLibraries
	static bool Import( std::string_view path, ModelAsset& outAsset );

	// Note: The asset built for drawing, see ModelAsset::BuildModelData: one mesh per object, one sub-mesh per material
	// (usemtl) in it, and every face cut into triangles
	static bool Import( std::string_view path, ModelData& outData );

	// Note: The mtllib lines first, then every position, UV and normal geometry by geometry, then each node's polygons
	// as an "o" line, a usemtl line wherever the material changes. OBJ has no hierarchy, so each geometry is written
	// where its node places it, and nodes without one are left out. Numbers are written exactly, so nothing drifts over
	// saves. Two nodes with the same name would come back as one
	static bool Export( std::string_view path, const ModelAsset& asset );
};
