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

// Note: The lower index first
struct PolygonEdge
{
	u32 a = 0;
	u32 b = 0;

	bool operator==( const PolygonEdge& rhs ) const = default;
	bool operator<( const PolygonEdge& rhs ) const { return a != rhs.a ? a < rhs.a : b < rhs.b; }
};

// The Model Editor's edits, most on one geometry with a ModelSource version running them on every mesh
namespace ModelOperations
{
// Note: The direction a loop cut's bands are stacked along, in the mesh's own space
enum class CutAxis
{
	Auto,
	X,
	Y,
	Z,
};

// Note: Each once even when polygons share it
std::vector<PolygonEdge> GetEdges( const PolygonMesh& mesh );

// Note: Normals follow with the inverse transpose, a mirroring transform also reverses the vertices
void Transform( PolygonMesh& mesh, const Matrix44& transform );

void FlipFaces( PolygonMesh& mesh );

// Note: Positions with polygons meeting at up to smoothingAngle degrees share a normal, empty list smooths all
void AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices = {} );

// Note: Returns how many positions were merged away, empty list merges all
u64 MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle, const std::vector<u32>& positions = {} );

// Note: Returns how many were dropped
u64 RemoveUnused( PolygonMesh& mesh );

// Note: Cut into a fan from the first vertex like drawing, so the model looks the same, empty list cuts all
u64 Triangulate( PolygonMesh& mesh, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outFirstTriangles = nullptr );

// Note: Like Blender's Limited Dissolve, joining into convex pieces within flatAngle
u64 MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices = {}, std::vector<u32>* outJoinedPolygons = nullptr );

// Note: Empty for the default material, it joins a sub-mesh that already uses it
bool SetMaterialSlot( PolygonMesh& mesh, u64 subMeshIndex, std::string_view materialSlot );

// Note: With the positions only they used, other loose vertices stay. False when nothing is removed
bool DeleteFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices );

// Note: The faces along them go too, like Blender's Delete Edges
bool DeleteEdges( PolygonMesh& mesh, const std::vector<PolygonEdge>& edges );

// Note: The faces using them go too, like Blender's Delete Vertices
bool DeleteVertices( PolygonMesh& mesh, const std::vector<u32>& positions );

// Note: Like Blender's Merge, all into one at their middle, or with bCollapse each group of them an edge links into its
// own. Weights are averaged, faces left with under three corners go and the faces around are smoothed again
bool MergeVertices( PolygonMesh& mesh, const std::vector<u32>& positions, bool bCollapse, float smoothingAngle );

// Note: The faces get copies of their positions, outMovedPositions, still where they were, with a quad along each side
// joining them to where they were. Region extrudes the faces as one piece, with sides only around it, individual each
// face on its own. The faces keep their indices, the sides come after
bool ExtrudeFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, bool bIndividual, float smoothingAngle, std::vector<u32>& outMovedPositions );

// Note: Like Blender's Loop Cut on the selected quads, each cut into cuts + 1 even bands across two opposite sides. Auto
// cuts the longer sides, the more upright ones when even, and carries the cut on across the selected quads it runs into.
// Faces around get the new vertices on their sides, other selected faces stay. outPolygons gets the selected faces'
// polygons afterwards
bool SubdivideFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, u32 cuts, CutAxis axis, float smoothingAngle, std::vector<u32>& outPolygons );

// Note: Faces on exactly the same positions as another, like two caps welded together, go with it. Returns how many went
u64 RemoveDoubledFaces( PolygonMesh& mesh );

// Note: Where a primitive sits on a face, from its corners in order: its bottom on the face's center and its up along the
// face's normal, square to the axes on a floor. On a rectangle a cube takes its width and depth, on a regular polygon of
// five sides or more a cylinder takes its radius and sides, lined up with them, and a sphere too, centered on it
Matrix44 PlaceOnFace( const std::vector<Vec3>& corners, PrimitiveParameters& inOutParameters );

bool HasJoints( const ModelSource& source );
u64  GetEdgeCount( const ModelSource& source );

// Note: Each mesh changes in its bone's own space
void Transform( ModelSource& source, const Matrix44& transform );

void FlipFaces( ModelSource& source );
void AutoSmooth( ModelSource& source, float smoothingAngle );
u64  MergeByDistance( ModelSource& source, float distance, float smoothingAngle );
u64  RemoveUnused( ModelSource& source );
u64  Triangulate( ModelSource& source );
u64  MergeFlatFaces( ModelSource& source, float flatAngle, float smoothingAngle );

// Note: The meshes it carries take the name too
bool RenameBone( ModelSource& source, u32 bone, std::string_view name );

// Note: With the meshes it carries, its children move up to its parent, staying where they are
bool DeleteBone( ModelSource& source, u32 bone );

// Note: A bone bound to a skin is moved like Blender's armature edit mode, the mesh stays and is bound to it again
bool SetBoneModelMatrix( ModelSource& source, u32 bone, const Matrix44& modelMatrix );

// Note: In a model with bound bones the bone is bound where it is added
u32 AddBone( ModelSource& source, u32 parent, const Matrix44& modelMatrix );

// Note: On a root bone of its own named like Blender's, Cube, Cube.001, placed in meters whatever the file's units and
// axes. Returns the bone, kNoIndex when the root matrix flattens
u32 AddMesh( ModelSource& source, std::string_view name, PolygonMesh geometry, const Matrix44& placement = Matrix44() );

// Note: Like Blender's Join, the others' geometry moves into the target's space, staying where it is, and the others
// go with their bones unless a bone is a joint. Weights follow the same bones, bound where the target's skin binds them.
// Returns the target's mesh index afterwards, kNoIndex when nothing joined
u32 JoinMeshes( ModelSource& source, u32 target, const std::vector<u32>& others );

// Note: Like 3ds Max's Affect Pivot Only, the mesh's bone goes to the model matrix while its geometry and the bones under
// it stay where they are. Not for a skinned mesh or a bound bone, whose vertices follow other matrices
bool SetMeshPivot( ModelSource& source, u32 meshIndex, const Matrix44& modelMatrix );

// Note: Where SetMeshPivot would put it to sit at the geometry's middle, or the middle of its bottom along the bone's
// up, keeping the bone's rotation and scale
Matrix44 GetGeometryPivot( const ModelSource& source, u32 meshIndex, bool bBottom );

// Note: The other bones are scaled to make up the rest, like Blender's auto normalize, 0 takes the bone off
bool SetBoneWeight( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight );

bool NormalizeWeights( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions );

// Note: Like Blender's Parent (Keep Transform) and Clear Parent with kNoIndex, it stays where it is. False for a parent
// under it or squashed flat
bool SetBoneParent( ModelSource& source, u32 bone, u32 parent );

// Note: Skins the mesh to the bones nearest each vertex, replacing its weights, like Blender's Automatic Weights. Blend
// is how far from each joint, as a share of the bone's length up to half, the two bones there shade into each other.
// Joints that don't deform are left out. False when no joint deforms
bool SetAutomaticWeights( ModelSource& source, u32 meshIndex, float blend = 0.25f );

// Note: Each joint named for a side, like Arm.L or LeftArm, moves its other side's bone to its mirror across X, adding
// it when missing, like Blender's Symmetrize. Returns how many it moved or added
u64 SymmetrizeBones( ModelSource& source, const std::vector<u32>& bones );

// Note: Auto key, like 3ds Max's: only what changed gets keys, bKeyAll keys everything like Set Key
bool KeyBoneTransform( ModelSource& source, u64 clipIndex, u32 bone, i64 time, const ScaledTransform& local, bool bKeyAll = false );

// Note: For kNoIndex every bone's
std::vector<i64> GetKeyTimes( const AnimationClip& clip, u32 bone );

// Note: For kNoIndex every bone's, a curve left without keys holds its default
bool DeleteKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 time );

// Note: Keys already at to are replaced
bool MoveKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 from, i64 to );

// Note: Onto a new bone beside the mesh's, with its bone's keys, returns that bone or kNoIndex. A mesh with a single
// sub-mesh is already on its own
u32 SplitSubMesh( ModelSource& source, u32 meshIndex, u64 subMeshIndex );
} // namespace ModelOperations
