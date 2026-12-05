#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>
#include <gfx/model/utils/fbxDocument.h>

#include <string_view>

// An FBX scene is a flat list of Objects, each with an id, a "Name\x00\x01Class" and a Properties70 list, tied
// together by Connections: "OO" child to parent, "OP" child to one of the parent's properties. Models form the
// hierarchy and own a Geometry and Materials, Textures connect to a material's color. A Deformer Skin on a
// geometry holds Cluster deformers, one per bone, connected to the bone's model, and a BindPose lists where
// models were bound. An AnimationStack holds AnimationLayers, whose AnimationCurveNodes drive a model's property
// through up to three AnimationCurves (d|X, d|Y, d|Z). FbxFile turns every Model into a bone of the ModelAsset,
// its Mesh geometry into a mesh on that bone, and its curves into plain position, rotation and scale ones
class FbxFile
{
public:
	// Note: Materials find textures by file name, a texture replaces the color it is connected to
	static bool Import( std::string_view path, ModelAsset& outAsset );

	static bool Import( std::string_view path, ModelData& outData );

	// Note: Import from a document already read, source only names it in errors
	static bool FromDocument( const FbxDocument& document, ModelAsset& outAsset, std::string_view source = "memory" );

	// Note: The whole document from the asset, in FBX 7.4 as the FBX SDK lays it out. Bones are written with plain
	// translation, rotation and scaling, so pivots and pre-rotations read in are already baked away
	static bool        Export( std::string_view path, const ModelAsset& asset );
	static FbxDocument ToDocument( const ModelAsset& asset );
};
