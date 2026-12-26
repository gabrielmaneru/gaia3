#pragma once

#include "polygonPrimitives.h"

#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/model/modelSource.h>
#include <core/model/polygonMesh.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// Note: The lower index goes first
struct PolygonEdge
{
	u32 a = 0;
	u32 b = 0;

	bool operator==( const PolygonEdge& rhs ) const = default;
	bool operator<( const PolygonEdge& rhs ) const { return a != rhs.a ? a < rhs.a : b < rhs.b; }
};

// The Model Editor's edits. Most work on one geometry, and some have a version that takes a ModelSource and does it on every mesh
namespace ModelOperations
{
// Note: The direction in which the bands of a loop cut follow each other, in the space of the mesh
enum class CutAxis
{
	Auto,
	X,
	Y,
	Z,
};

// Note: Each edge only appears once, even when several polygons share it
std::vector<PolygonEdge> GetEdges( const PolygonMesh& mesh );

// Note: The normals use the inverse transpose. A transform that mirrors also reverses the order of the vertices
void Transform( PolygonMesh& mesh, const Matrix44& transform );

void FlipFaces( PolygonMesh& mesh );

// Note: The polygons around a position share its normal when the angle between them is at most smoothingAngle degrees. An empty list smooths
// every polygon
void AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices = {} );

// Note: Returns how many positions it removed. An empty list merges every position
u64 MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle, const std::vector<u32>& positions = {} );

// Note: Returns how many it removed
u64 RemoveUnused( PolygonMesh& mesh );

// Note: Cuts each polygon in a fan from its first vertex, as it is drawn, so the model looks the same. An empty list cuts every polygon
u64 Triangulate( PolygonMesh& mesh, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outFirstTriangles = nullptr );

// Note: Like Limited Dissolve in Blender, joins the polygons that are flat together within flatAngle degrees into convex ones
u64 MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outJoinedPolygons = nullptr );

// Note: An empty name is the default material. The sub-mesh joins the one that already has that material
bool SetMaterialSlot( PolygonMesh& mesh, u64 subMeshIndex, std::string_view materialSlot );

// Note: Also deletes the positions that only these faces used. Other loose vertices stay. Returns false when there is nothing to delete
bool DeleteFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices );

// Note: Also deletes the faces that have these edges, like Delete Edges in Blender
bool DeleteEdges( PolygonMesh& mesh, const std::vector<PolygonEdge>& edges );

// Note: Also deletes the faces that have these vertices, like Delete Vertices in Blender
bool DeleteVertices( PolygonMesh& mesh, const std::vector<u32>& positions );

// Note: Like Merge in Blender, joins all the vertices in their middle. With bCollapse, each group joined by edges goes to its own middle.
// Averages the weights, deletes the faces with less than three corners, and smooths the faces around
bool MergeVertices( PolygonMesh& mesh, const std::vector<u32>& positions, bool bCollapse, float smoothingAngle );

// Note: The faces get copies of their positions, given in outMovedPositions. They start at the same place, with a quad between each side and
// the old one. Without bIndividual the faces move as one piece and only its border has sides, and with it each face has its own sides. The
// faces keep their indices, and the sides go after them
bool ExtrudeFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, bool bIndividual, float smoothingAngle, std::vector<u32>& outMovedPositions );

// Note: Like Loop Cut in Blender, cuts each selected quad into cuts + 1 equal bands across two opposite sides. Auto cuts the longer sides, or
// the more upright ones when they are equal, and goes on to the selected quads across them. The faces around get the new vertices on
// their sides, and selected faces that aren't quads don't change. outPolygons has the selected faces after the cut
bool SubdivideFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, u32 cuts, CutAxis axis, float smoothingAngle, std::vector<u32>& outPolygons );

// Note: Removes every face that has another one on exactly the same positions, like two caps welded together. Returns how many it removed
u64 RemoveDoubledFaces( PolygonMesh& mesh );

// Note: Where to place a primitive on a face, given its corners in order. The bottom goes on the middle of the face, and up is the normal of
// the face, aligned with the axes on a floor. A cube takes the width and depth of a rectangle. On a regular polygon with five sides or
// more, a cylinder or a capsule takes its radius and number of sides, and so does a sphere, whose center goes on the face
Matrix44 PlaceOnFace( const std::vector<Vec3>& corners, PrimitiveParameters& inOutParameters );

bool HasJoints( const ModelSource& source );
u64  GetEdgeCount( const ModelSource& source );

// Note: The geometry of each mesh changes in the space of its bone
void Transform( ModelSource& source, const Matrix44& transform );

void FlipFaces( ModelSource& source );
void AutoSmooth( ModelSource& source, float smoothingAngle );
u64  MergeByDistance( ModelSource& source, float distance, float smoothingAngle );
u64  RemoveUnused( ModelSource& source );
u64  Triangulate( ModelSource& source );
u64  MergeFlatFaces( ModelSource& source, float flatAngle, float smoothingAngle );

// Note: Also renames the meshes on the bone
bool RenameBone( ModelSource& source, u32 bone, std::string_view name );

// Note: Also deletes the meshes on the bone. Its children go to its parent, and stay where they are
bool DeleteBone( ModelSource& source, u32 bone );

// Note: Moves a bound bone like the armature edit mode of Blender: the mesh stays and is bound to the bone again
bool SetBoneModelMatrix( ModelSource& source, u32 bone, const Matrix44& modelMatrix );

// Note: In a model with bound bones, the new bone is bound where it is added
u32 AddBone( ModelSource& source, u32 parent, const Matrix44& modelMatrix );

// Note: Adds the mesh on a new root bone, named like in Blender: Cube, Cube.001. placement is in meters, for any units and axes of the file.
// Returns the bone, or kNoIndex when the root matrix has a scale of 0
u32 AddMesh( ModelSource& source, std::string_view name, PolygonMesh geometry, const Matrix44& placement = Matrix44() );

// Note: Like Join in Blender, moves the geometry of the other meshes to the target. They stay in place, and are deleted with their bones,
// except for joints. The weights keep the same bones, bound like in the target's skin. Returns the new index of the target, or kNoIndex when
// nothing was joined
u32 JoinMeshes( ModelSource& source, u32 target, const std::vector<u32>& others );

// Note: Like Affect Pivot Only in 3ds Max, moves the bone of the mesh while the geometry and the bones under it stay where they are. It doesn't
// work for a skinned mesh or a bound bone, as their vertices depend on other matrices
bool SetMeshPivot( ModelSource& source, u32 meshIndex, const Matrix44& modelMatrix );

// Note: The matrix for SetMeshPivot that puts the pivot in the middle of the geometry, or in the middle of its bottom along the up of the bone.
// Keeps the rotation and scale of the bone
Matrix44 GetGeometryPivot( const ModelSource& source, u32 meshIndex, bool bBottom );

// Note: Scales the other bones to add up to 1, like Auto Normalize in Blender. A weight of 0 removes the bone
bool SetBoneWeight( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight );

bool NormalizeWeights( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions );

// Note: Like Parent (Keep Transform) in Blender, the bone stays where it is. kNoIndex is like Clear Parent. Returns false when the parent is
// under the bone or has a scale of 0
bool SetBoneParent( ModelSource& source, u32 bone, u32 parent );

// Note: Replaces the weights of the mesh, so each vertex follows the bones nearest to it, like Automatic Weights in Blender. blend is how far
// from a joint its two bones mix, compared to the length of the bone, up to 0.5. Joints that don't deform are left out. Returns false when
// there are none that do
bool SetAutomaticWeights( ModelSource& source, u32 meshIndex, float blend = 0.25f );

// Note: For each joint with a side in its name, like Arm.L or LeftArm, moves the joint of the other side to its mirror across X, or adds it when
// it doesn't exist. Like Symmetrize in Blender. Returns how many it moved or added
u64 SymmetrizeBones( ModelSource& source, const std::vector<u32>& bones );

// Note: The name, with a number when another clip has it
std::string GetUniqueClipName( const ModelSource& source, std::string_view name );

// Note: Adds an empty clip of a second, which shows the model at rest. Returns its index, or kNoIndex for a model without bones. Clips are named
// like bones: Clip, Clip.001
u32 AddClip( ModelSource& source );

// Note: Returns the index of the copy, or kNoIndex when there is no such clip
u32 DuplicateClip( ModelSource& source, u64 clipIndex );

// Note: Returns false when the name is empty or another clip has it, as clips are found by their name
bool RenameClip( ModelSource& source, u64 clipIndex, std::string_view name );

bool DeleteClip( ModelSource& source, u64 clipIndex );

// Note: Makes the clip a loop: its last frame gets the values and slopes of the first. An angle can end some whole turns away, like a wheel's
bool MatchClipEnds( ModelSource& source, u64 clipIndex );

// Note: The marks stay in order of time, so moving one can change its index
bool AddMark( ModelSource& source, u64 clipIndex, std::string_view name, i64 time );
bool MoveMark( ModelSource& source, u64 clipIndex, u64 markIndex, i64 time );
bool RenameMark( ModelSource& source, u64 clipIndex, u64 markIndex, std::string_view name );
bool DeleteMark( ModelSource& source, u64 clipIndex, u64 markIndex );

// Note: Marks the moments where the two feet pass each other, and gives the clip the speed that the one on the ground goes back at. The other
// marks stay. Returns false when the feet don't walk in that clip
bool                  FindSteps( ModelSource& source, u64 clipIndex, u32 firstFoot, u32 secondFoot );
constexpr const char* kFeetTogetherMark = "feetTogether";

// Note: Only adds keys for the values that changed, like Auto Key in 3ds Max. With bKeyAll adds keys for every value, like Set Key
bool KeyBoneTransform( ModelSource& source, u64 clipIndex, u32 bone, i64 time, const ScaledTransform& local, bool bKeyAll = false );

// Note: kNoIndex gives the times of every bone
std::vector<i64> GetKeyTimes( const AnimationClip& clip, u32 bone );

// Note: kNoIndex deletes the keys of every bone. A curve without keys keeps its default value
bool DeleteKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 time );

// Note: Replaces the keys that were already at to
bool MoveKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 from, i64 to );

// Note: Moves the sub-mesh to a new bone next to the one of the mesh, with the same keys. Returns the bone, or kNoIndex when the mesh only has
// one sub-mesh
u32 SplitSubMesh( ModelSource& source, u32 meshIndex, u64 subMeshIndex );
} // namespace ModelOperations
