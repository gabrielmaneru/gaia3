#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>

#include <string_view>

// Note: Reads and writes FBX files through FbxDocument, the way ObjFile does OBJ files. Reading turns the file's models
// into nodes, their meshes into geometries and its materials into the asset's own, keeping the file's values and its
// axes and units, see ModelAsset::fileToModel. The document itself is kept in the asset, so writing updates it with the
// asset's changes and keeps everything else, like skins and animation, as it was
class FbxFile
{
public:
	// Note: Every Model of the file becomes a node, in file order, under its parent. A Mesh model gets its geometry:
	// positions, polygons, the first normal and UV layers per corner, and each polygon's material. Its transform is
	// the file's whole local transform, pre and post rotations and pivots included, its geometric transform the
	// node's geometryTransform. Materials take their diffuse and emissive colours and the diffuse, transparency,
	// emissive and normal textures, found by file name. A texture replaces the colour it is connected to
	static bool Import( std::string_view path, ModelAsset& outAsset );

	// Note: The asset built for drawing, see ModelAsset::BuildModelData
	static bool Import( std::string_view path, ModelData& outData );

	// Note: Writes the asset's source document with the asset's changes: node names, every geometry's polygons, normals,
	// UVs and materials, deleted nodes removed, and new ones added. Values the asset didn't change are left exactly as
	// they were. Only assets read from an FBX file can be written for now, and node transforms are kept as the file had
	// them, nothing edits them yet
	static bool Export( std::string_view path, const ModelAsset& asset );
};
