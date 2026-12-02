#pragma once

#include <core/types.h>
#include <gfx/model/modelAsset.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>

#include <string>
#include <string_view>
#include <vector>

// The Model Editor's edits, most on one geometry with a ModelAsset version running them on every mesh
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

// Note: Each mesh changes in its bone's own space
void Transform( ModelAsset& asset, const Matrix44& transform );

void FlipFaces( ModelAsset& asset );
void AutoSmooth( ModelAsset& asset, float smoothingAngle );
u64  MergeByDistance( ModelAsset& asset, float distance, float smoothingAngle );
u64  RemoveUnused( ModelAsset& asset );
u64  Triangulate( ModelAsset& asset );
u64  MergeFlatFaces( ModelAsset& asset, float flatAngle, float smoothingAngle );

// Note: The meshes it carries take the name too
bool RenameBone( ModelAsset& asset, u32 bone, std::string_view name );

// Note: With the meshes it carries, its children move up to its parent, staying where they are
bool DeleteBone( ModelAsset& asset, u32 bone );

// Note: A bone bound to a skin is moved like Blender's armature edit mode, the mesh stays and is bound to it again
bool SetBoneModelMatrix( ModelAsset& asset, u32 bone, const Matrix44& modelMatrix );

// Note: In a model with bound bones the bone is bound where it is added
u32 AddBone( ModelAsset& asset, u32 parent, const Matrix44& modelMatrix );

// Note: The other bones are scaled to make up the rest, like Blender's auto normalize, 0 takes the bone off
bool SetBoneWeight( ModelAsset& asset, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight );

bool NormalizeWeights( ModelAsset& asset, u32 meshIndex, const std::vector<u32>& positions );

// Note: Auto key, like 3ds Max's: only what changed gets keys, bKeyAll keys everything like Set Key
bool KeyBoneTransform( ModelAsset& asset, u64 clipIndex, u32 bone, i64 time, const ::Transform& local, bool bKeyAll = false );

// Note: For kNoIndex every bone's
std::vector<i64> GetKeyTimes( const AnimationClip& clip, u32 bone );

// Note: For kNoIndex every bone's, a curve left without keys holds its default
bool DeleteKeys( ModelAsset& asset, u64 clipIndex, u32 bone, i64 time );

// Note: Keys already at to are replaced
bool MoveKeys( ModelAsset& asset, u64 clipIndex, u32 bone, i64 from, i64 to );

// Note: Onto a new bone beside the mesh's, with its bone's keys, returns that bone or kNoIndex. A mesh with a single
// sub-mesh is already on its own
u32 SplitSubMesh( ModelAsset& asset, u32 meshIndex, u64 subMeshIndex );
} // namespace ModelOperations
