#pragma once

#include <core/types.h>
#include <gfx/material.h>
#include <gfx/model/animation.h>
#include <gfx/model/modelData.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>
#include <math/transform.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

class FbxDocument;

// Note: One node of a model's hierarchy, like an OBJ object or an FBX model. Its transform places it inside its parent,
// or inside the model for a root, and its geometry is drawn there. A node without a geometry only places its children,
// like a bone or a group
struct ModelNode
{
	static constexpr u32 kNoIndex = ~0u;

	std::string name;
	u32         parent   = kNoIndex;
	Transform   transform;
	u32         geometry = kNoIndex;

	// Note: Moves the node's geometry only, not its children, like FBX's geometric transform. Identity for most nodes
	Transform geometryTransform;

	// Note: The node's place in its parent as the FBX file keeps it, in the parts its animation changes. transform is
	// made from it when read and is what places the node when nothing animates it, an edited transform isn't written
	// back into it yet. Empty for nodes that didn't come from FBX
	std::optional<TransformParts> transformParts;

	// Note: What the file calls the node, like "Mesh", "LimbNode" for a bone or "Null" for a group, empty for OBJ
	std::string type;

	// Note: Where the node was in the model when its skin was bound, the file's bind pose, in the file's space
	std::optional<Matrix44> bindPose;

	// Note: The ids of the node and its geometry in the file it came from, 0 for ones made since, so writing the file
	// again can find them
	i64 sourceId         = 0;
	i64 sourceGeometryId = 0;

	bool IsBone() const { return type == "LimbNode"; }

	// Note: Changes transform, and the FBX parts with it when the node has them, so its animation and the file follow
	void SetTransform( const Transform& newTransform );
};

// Note: One bone of a skin: the node that moves the vertices, and the matrices from when the vertices were tied to it,
// FBX's Transform and TransformLink of a cluster. meshBindMatrix takes the mesh into the bone's space as it was then,
// so it is the bone's inverse times the mesh's place. boneBindMatrix is where the bone was, in the file's space
struct SkinBone
{
	u32      node = ModelNode::kNoIndex;
	Matrix44 meshBindMatrix;
	Matrix44 boneBindMatrix;
	i64      sourceId = 0;
};

// Note: What ties a geometry's vertices to bones, an FBX skin. Each position's weights are in the geometry,
// PolygonMesh::weights, naming these bones by their place in the list
struct ModelSkin
{
	u32                   geometry = ModelNode::kNoIndex;
	std::vector<SkinBone> bones;
	i64                   sourceId = 0;
};

// Note: For each triangle and vertex of a ModelData built from a ModelAsset, where it came from: the node it is drawn
// by, and the polygon or position within that node's geometry
struct ModelAssetLookups : PolygonMeshLookups
{
	std::vector<u32> triangleToNode;
};

// Note: A whole model as the Model Editor edits it, whatever file it came from: the node hierarchy, the geometries the
// nodes draw, and where the materials are. Every format reads into one and writes from one, keeping what it can hold.
// Values stay as the file has them, in its own axes and units, fileToModel turns them into the engine's. Geometries
// stay in their own node's space, so editing a node's transform doesn't touch its polygons. Each geometry belongs to
// one node
struct ModelAsset
{
	std::vector<ModelNode>   nodes;
	std::vector<PolygonMesh> geometries;

	// Note: The file's axes and units into the engine's, Y up and metres, like an FBX file in centimetres with Z up.
	// Identity for OBJ files, which have neither
	Matrix44 fileToModel;

	// Note: Materials stored in the model itself, as FBX files keep them. A polygon's material is looked up here by
	// name first, then in materialLibraries
	std::vector<MaterialData> materials;

	// Note: The .mtl files the polygons' materials are looked up in, by material name
	std::vector<std::string> materialLibraries;

	// Note: The skins tying geometries to bones, at most one per geometry, and the animations
	std::vector<ModelSkin>     skins;
	std::vector<AnimationClip> clips;

	// Note: The frames a second the animation is keyed at, the file's own, so keys land on whole frames
	double frameRate = 30.0;

	// Note: The FBX file the asset was read from, as it was read, so writing it again keeps everything the asset doesn't
	// hold, like cameras or lights. Null for anything else
	std::shared_ptr<const FbxDocument> sourceDocument;

	// Note: True without a single polygon to draw
	bool IsEmpty() const;

	// Note: Where a node sits in the model, its transform after all its parents' and fileToModel. Just fileToModel for
	// an index out of range
	Matrix44 GetModelMatrix( u32 nodeIndex ) const;

	// Note: Where a node's geometry sits in the model, the node's model matrix with its geometry transform
	Matrix44 GetGeometryMatrix( u32 nodeIndex ) const;

	// Note: The node that draws the geometry, kNoIndex when none does
	u32 FindGeometryNode( u32 geometryIndex ) const;

	// Note: The skin of a geometry, nullptr when nothing skins it
	const ModelSkin* FindSkin( u32 geometryIndex ) const;

	// Note: The material stored in the model with that name, nullptr when it is in a library or nowhere
	const MaterialData* FindMaterial( std::string_view name ) const;

	// Note: Adds a node with its own geometry and returns its index
	u32 AddNode( const std::string& name, PolygonMesh geometry, u32 parent = ModelNode::kNoIndex );

	// Note: Counted over every geometry
	u64 GetTriangleCount() const;
	u64 GetEdgeCount() const;

	// Note: Fills outData for drawing, in the model's space: one mesh per node, in node order, named after the node, so
	// mesh and node indices match. A node without a geometry gets an empty mesh. Each geometry is moved by its node's
	// geometry matrix, see PolygonMesh::AppendModelData for how it is cut. A model with skins or clips also gets its
	// skeleton and each vertex's bones, see ModelSkeleton
	void BuildModelData( ModelData& outData, ModelAssetLookups* outLookups = nullptr ) const;

private:
	// Note: The palette entries of one node's vertices, from firstVertex to the end of outData: one for the node, and
	// one per bone of its geometry's skin
	void AddVertexBones( u32 nodeIndex, const PolygonMesh& geometry, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelData& outData ) const;
};
