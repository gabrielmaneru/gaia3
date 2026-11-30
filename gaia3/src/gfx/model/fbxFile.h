#pragma once

#include <gfx/model/modelAsset.h>
#include <gfx/model/modelData.h>

#include <string_view>

// An FBX scene is a flat list of Objects, each with an id, a "Name\x00\x01Class" and a Properties70 list, tied
// together by Connections: "OO" child to parent, "OP" child to one of the parent's properties. Models form the
// hierarchy and own a Geometry and Materials, Textures connect to a material's colour. A Deformer Skin on a
// geometry holds Cluster deformers, one per bone, connected to the bone's model, and a BindPose lists where
// models were bound. An AnimationStack holds AnimationLayers, whose AnimationCurveNodes drive a model's property
// through up to three AnimationCurves (d|X, d|Y, d|Z). FbxFile reads them into a ModelAsset and writes the
// asset's changes back into the document it kept, so everything it doesn't hold stays as it was
class FbxFile
{
public:
	// Note: Materials find textures by file name, a texture replaces the colour it is connected to
	static bool Import( std::string_view path, ModelAsset& outAsset );

	static bool Import( std::string_view path, ModelData& outData );

	// Todo: Only assets read from an FBX file can be written
	static bool Export( std::string_view path, const ModelAsset& asset );
};
