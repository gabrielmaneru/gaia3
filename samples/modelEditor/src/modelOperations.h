#pragma once

#include <core/types.h>
#include <gfx/model/modelAsset.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>

#include <string>
#include <string_view>
#include <vector>

// The Model Editor's edits, most on one geometry with a ModelAsset version running them on every geometry
namespace ModelOperations
{
// Note: Normals follow with the inverse transpose, a mirroring transform also reverses the vertices
void Transform( PolygonMesh& mesh, const Matrix44& transform );

void FlipFaces( PolygonMesh& mesh );

// Note: Positions with polygons meeting at up to smoothingAngle degrees share a normal, empty list smooths all
void AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices = {} );

// Note: Returns how many positions were merged away
u64 MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle );

// Note: Returns how many were dropped
u64 RemoveUnused( PolygonMesh& mesh );

// Note: Cut into a fan from the first vertex like drawing, so the model looks the same, empty list cuts all
u64 Triangulate( PolygonMesh& mesh, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outFirstTriangles = nullptr );

// Note: Like Blender's Limited Dissolve, joining into convex pieces within flatAngle
u64 MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outJoinedPolygons = nullptr );

// Note: Empty for the default material, it joins a sub-mesh that already uses it
bool SetMaterialSlot( PolygonMesh& mesh, u64 subMeshIndex, std::string_view materialSlot );

// Note: Each geometry changes in its node's own space
void Transform( ModelAsset& asset, const Matrix44& transform );

void FlipFaces( ModelAsset& asset );
void AutoSmooth( ModelAsset& asset, float smoothingAngle );
u64  MergeByDistance( ModelAsset& asset, float distance, float smoothingAngle );
u64  RemoveUnused( ModelAsset& asset );
u64  Triangulate( ModelAsset& asset );
u64  MergeFlatFaces( ModelAsset& asset, float flatAngle, float smoothingAngle );

bool RenameNode( ModelAsset& asset, u64 nodeIndex, std::string_view name );

// Note: Its children move up to its parent, staying where they are
bool DeleteNode( ModelAsset& asset, u64 nodeIndex );

// Note: A bone bound to a skin is moved like Blender's armature edit mode, the mesh stays and is bound to it again
bool SetNodeModelMatrix( ModelAsset& asset, u64 nodeIndex, const Matrix44& modelMatrix );

// Note: In a model with a bind pose the bone is bound where it is added
u32 AddBone( ModelAsset& asset, u32 parent, const Matrix44& modelMatrix );

// Note: The other bones are scaled to make up the rest, like Blender's auto normalize, 0 takes the bone off
bool SetBoneWeight( ModelAsset& asset, u32 nodeIndex, const std::vector<u32>& positions, u32 boneNode, float weight );

bool NormalizeWeights( ModelAsset& asset, u32 nodeIndex, const std::vector<u32>& positions );

// Note: Auto key, like 3ds Max's: only what changed gets keys, bKeyAll keys everything like Set Key
bool KeyNodeTransform( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 time, const ::Transform& local, bool bKeyAll = false );

// Note: For kNoIndex every node's
std::vector<i64> GetKeyTimes( const AnimationClip& clip, u32 nodeIndex );

// Note: For kNoIndex every node's, a curve left without keys holds its default
bool DeleteKeys( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 time );

// Note: Keys already at to are replaced
bool MoveKeys( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 from, i64 to );

// Note: A geometry with a single sub-mesh is already on its own
bool SplitSubMesh( ModelAsset& asset, u64 nodeIndex, u64 subMeshIndex );
} // namespace ModelOperations
