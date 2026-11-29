#pragma once

#include <core/types.h>
#include <gfx/model/modelAsset.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>

#include <string>
#include <string_view>
#include <vector>

// Note: The Model Editor's edits, made while preparing a model rather than while a game runs. Most work on one geometry,
// a PolygonMesh, and have a ModelAsset version further down that runs them on every geometry. The node edits change the
// hierarchy. They change only the asset, building the ModelData to draw is up to the caller. Node edits return false,
// changing nothing, for an index out of range. A sub-mesh index counts a geometry's materials in the order they first
// appear, as PolygonMesh::GetMaterialSlots lists them
namespace ModelOperations
{
// Note: Moves, turns and scales every position. Normals follow with the inverse transpose, so they stay at right
// angles to the surface even under uneven scale. A mirroring transform also reverses the corners, so faces keep facing
// out
void Transform( PolygonMesh& mesh, const Matrix44& transform );

// Note: Turns every face around, reversed corners and normals pointing the other way
void FlipFaces( PolygonMesh& mesh );

// Note: Works out the corners' normals from the polygons around them, like Blender's Auto Smooth. Polygons meeting at a
// position at up to smoothingAngle degrees share a smooth normal there and sharper edges stay hard, 0 gives flat faces
// and 180 smooths everything. Each polygon counts by the angle it makes at the corner. Only the corners of the given
// polygons change, all of them when the list is empty
void AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices = {} );

// Note: Merges positions closer than distance into one, like Blender's Merge by Distance, then drops polygons that
// collapsed below three corners and positions nothing uses. The polygons around merged positions are smoothed again
// with smoothingAngle. Returns how many positions were merged away
u64 MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle );

// Note: Drops the positions, UVs and normals no corner uses. Returns how many were dropped
u64 RemoveUnused( PolygonMesh& mesh );

// Note: Cuts faces with more than three corners into triangles, like Blender's Triangulate Faces. Each is cut into a fan
// from its first corner, the way drawing already cuts it, so the model looks the same, and every corner keeps its UV
// and normal. The triangles take the face's place in the list, in order. Only the given polygons are cut, all of them
// when the list is empty. outFirstTriangles lists where each cut face's first triangle went. Returns how many
// triangles were added beyond the faces that were there
u64 Triangulate( PolygonMesh& mesh, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outFirstTriangles = nullptr );

// Note: Joins neighbouring faces that lie flat against each other into one polygon, like Blender's Limited Dissolve, so
// a triangulated cube becomes six quads. Faces join across a side they share when they are in the same mesh and
// material, bend by at most flatAngle degrees from the face the group started from, and have the same UVs along that
// side and across the face, so UV seams stay and mirrored textures don't stretch. A group grows one face at a time and
// only takes a face that keeps its outline one convex polygon, which BuildModelData's fan can draw, so a long or bent
// flat area, like a roof around a courtyard, joins into several convex pieces. Only groups started from the given
// polygons join, all of them when the list is empty. Each joined group takes the place of its first polygon,
// outJoinedPolygons lists those places. Joined faces get new normals with smoothingAngle, as Auto Smooth would give
// them. Vertices left inside joined faces are dropped, with anything else unused. Returns how many polygons were joined
// away
u64 MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outJoinedPolygons = nullptr );

// Note: Draws the sub-mesh with another material of the model's libraries, empty for the default one. It joins a
// sub-mesh that already uses that material
bool SetMaterialSlot( PolygonMesh& mesh, u64 subMeshIndex, std::string_view materialSlot );

// Note: The whole model moved, turned and scaled as one, in the model's space. Each geometry changes in its node's own
// space, so it lands where the transform puts it whatever its node's transform is
void Transform( ModelAsset& asset, const Matrix44& transform );

// Note: The geometry edits above, on every geometry of the model. The counts are added up
void FlipFaces( ModelAsset& asset );
void AutoSmooth( ModelAsset& asset, float smoothingAngle );
u64  MergeByDistance( ModelAsset& asset, float distance, float smoothingAngle );
u64  RemoveUnused( ModelAsset& asset );
u64  Triangulate( ModelAsset& asset );
u64  MergeFlatFaces( ModelAsset& asset, float flatAngle, float smoothingAngle );

bool RenameNode( ModelAsset& asset, u64 nodeIndex, std::string_view name );

// Note: Removes the node and its geometry. Its children move up to its parent, staying where they are in the model
bool DeleteNode( ModelAsset& asset, u64 nodeIndex );

// Note: Puts a node at modelMatrix, its place in the model, fileToModel included, its children moving along. A bone
// the file bound a skin to is moved like in Blender's armature edit mode: its bind pose and its skins' bind matrices
// move with it and its children, so the mesh stays where it is and is tied to the bones where they now are. Its own
// transform follows when it matched the bind pose, and is otherwise left as the animation's rest. Any other node just
// takes its new transform inside its parent
bool SetNodeModelMatrix( ModelAsset& asset, u64 nodeIndex, const Matrix44& modelMatrix );

// Note: Adds a bone at modelMatrix, its place in the model, under parent, or as a root for kNoIndex, and returns its
// index. It is named Bone, then Bone.001 and on, like Blender. Its transform places it inside its parent as the parent
// is shown: where it was bound when it has a bind pose. In a model with a bind pose the bone gets one too, where it is
// added, so skins can be tied to it
u32 AddBone( ModelAsset& asset, u32 parent, const Matrix44& modelMatrix );

// Note: Sets how much boneNode moves each of the positions of nodeIndex's geometry, from 0 to 1. Each position's other
// bones are scaled to make up the rest, so they still add up to 1, like Blender's auto normalize; weight 0 takes the
// bone off. A bone the geometry's skin doesn't have yet is added to it, tied where the bone and mesh are bound, or
// are now without a bind pose, and a geometry without a skin gets one. False when nothing changed
bool SetBoneWeight( ModelAsset& asset, u32 nodeIndex, const std::vector<u32>& positions, u32 boneNode, float weight );

// Note: Scales each position's weights to add up to 1, dropping the ones at 0. False when nothing changed
bool NormalizeWeights( ModelAsset& asset, u32 nodeIndex, const std::vector<u32>& positions );

// Note: Auto key, like 3ds Max's: keys a node's place inside its parent, local, at time in ticks, in the clip's first
// layer. Only the translation, rotation or scaling that changed get keys, on all three of their curves. A curve made
// for it first gets a key at the clip's start holding the value it had, so the rest of the clip keeps it. Rotations
// take the turn nearest the one they had, so a key doesn't spin the long way round. A key already at that time is
// changed, new ones take their neighbour's interpolation. bKeyAll keys all three even when they didn't change, like
// Set Key. False when nothing changed
bool KeyNodeTransform( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 time, const ::Transform& local, bool bKeyAll = false );

// Note: The times of the clip's keys, of one node's channels, or every node's for kNoIndex, each once and in order
std::vector<i64> GetKeyTimes( const AnimationClip& clip, u32 nodeIndex );

// Note: Removes the keys at time, of one node or every node for kNoIndex. A curve left without keys holds its default.
// False when there were none
bool DeleteKeys( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 time );

// Note: Moves the keys at from to to, of one node or every node for kNoIndex, replacing keys already there. False when
// there were none to move
bool MoveKeys( ModelAsset& asset, u64 clipIndex, u32 nodeIndex, i64 from, i64 to );

// Note: Moves one sub-mesh into a new node of its own, with the same parent and transform, placed right after its old
// node and named after both. A geometry with a single sub-mesh is already on its own
bool SplitSubMesh( ModelAsset& asset, u64 nodeIndex, u64 subMeshIndex );
} // namespace ModelOperations