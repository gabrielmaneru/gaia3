#pragma once

#include <core/model/formats/fbxDocument.h>
#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/modelSource.h>

#include <string_view>

// An FBX scene is a flat list of Objects, each with an id, a "Name\x00\x01Class" and a Properties70 list. Connections join them: "OO" from a
// child to its parent, and "OP" from a child to one of the parent's properties. Models make the hierarchy, and have a Geometry and Materials.
// Textures connect to a color of a material. A Skin deformer on a geometry has a Cluster for each bone, connected to the bone's model, and a
// BindPose says where the models were bound. An AnimationStack has AnimationLayers, whose AnimationCurveNodes drive a property of a model
// with up to three AnimationCurves (d|X, d|Y, d|Z). FbxFile makes a bone of the ModelSource from every Model, a mesh on that bone from its
// geometry, and plain position, rotation and scale curves from its animation
class FbxFile
{
public:
	// Note: Textures are found by file name, and replace the color they are connected to
	static bool Import( std::string_view path, ModelSource& outSource );

	static bool Import( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData );

	// Note: Imports a document that is already read. The bones keep the order of the file, for what else has their indices, and SortBones has to be
	// called after it. path is only used in errors
	static bool FromDocument( const FbxDocument& document, ModelSource& outSource, std::string_view path = "memory" );

	// Note: Writes FBX 7.4 like the FBX SDK does. Bones only have translation, rotation and scale, as pivots and pre-rotations were applied when
	// the file was read
	static bool        Export( std::string_view path, const ModelSource& source );
	static FbxDocument ToDocument( const ModelSource& source );
};
