#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>

#include <string_view>

// Note: Reads and writes FBX files through FbxDocument, the way ObjFile does OBJ files. Reading turns the file's models
// into nodes, their meshes into geometries and its materials into the asset's own, keeping the file's values and its
// axes and units, see ModelAsset::fileToModel, along with skins, the bind pose and animation. The document itself is
// kept in the asset, so writing updates it with the asset's changes and keeps everything else, like cameras, as it was
class FbxFile
{
public:
	// Note: Every Model of the file becomes a node, in file order, under its parent. A Mesh model gets its geometry:
	// positions, polygons, the first normal and UV layers per corner, and each polygon's material. Its transform is
	// the file's whole local transform, pre and post rotations and pivots included, also kept in those parts for
	// animation, and its geometric transform the node's geometryTransform. Materials take their diffuse and emissive
	// colours and the diffuse, transparency, emissive and normal textures, found by file name. A texture replaces the
	// colour it is connected to
	static bool Import( std::string_view path, ModelAsset& outAsset );

	// Note: The asset built for drawing, see ModelAsset::BuildModelData
	static bool Import( std::string_view path, ModelData& outData );

	// Note: Writes the asset's source document with the asset's changes: node names and transforms, every geometry's
	// polygons, normals, UVs and materials, skin weights and bind matrices, the bind pose, animation keys, deleted nodes
	// removed with what only served them, and new nodes and skins added. Values the asset didn't change are left exactly
	// as they were, and new animation curves and curve nodes added to their layer. Only assets read from an FBX file can be
	// written for now, and new clips and layers aren't written
	static bool Export( std::string_view path, const ModelAsset& asset );
};
