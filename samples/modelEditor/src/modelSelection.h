#pragma once

#include <core/types.h>
#include <gfx/polygonMesh.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

// Note: What a click in the Viewport selects, like Blender's edit modes, on the keys 1 to 5
enum class SelectionMode
{
	Vertex,
	Edge,
	Face,
	SubMesh,
	Mesh
};

constexpr int kSelectionModeCount = 5;

// Note: Where points of the model land on the render target, in pixels from its top left. modelViewProjection takes
// the model's own space to clip space
struct ScreenProjection
{
	Matrix44 modelViewProjection;
	rect     size = {};

	// Note: False for a point behind the camera, which has no place on the screen
	bool Project( const Vec3& point, Vec2& outPixel ) const;
};

// Note: Turns a clicked polygon into what each mode selects
namespace ModelSelection
{
const char* GetModeName( SelectionMode mode );

// Note: The sub-mesh the polygon draws in, counted as ModelOperations::GetSubMeshSlots counts them
u32 GetSubMeshIndex( const PolygonMesh& mesh, u32 polygonIndex );

// Note: The position of the polygon's corner that lands nearest pixel, kNoIndex when every corner is behind the camera
u32 FindNearestVertex( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel );

// Note: The polygon's side that lands nearest pixel, false when no side is in front of the camera
bool FindNearestEdge( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel, PolygonEdge& outEdge );

// Note: How many polygons use a position, the faces a vertex belongs to
u32 CountFacesAtVertex( const PolygonMesh& mesh, u32 positionIndex );

// Note: The positions a polygon's corners use, each once
std::vector<u32> GetPolygonPositions( const PolygonMesh& mesh, u32 polygonIndex );

// Note: The positions a mesh's polygons use, or only its sub-mesh's when subMeshIndex isn't -1, each once
std::vector<u32> GetMeshPositions( const PolygonMesh& mesh, u32 meshIndex, int subMeshIndex );

// Note: A mesh's polygons, or only its sub-mesh's when subMeshIndex isn't -1, in order
std::vector<u32> GetMeshPolygons( const PolygonMesh& mesh, u32 meshIndex, int subMeshIndex );

// Note: The polygons that use any of the positions, whose normals change when they move
std::vector<u32> GetPolygonsAtPositions( const PolygonMesh& mesh, const std::vector<u32>& positions );

// Note: The average of the positions, where the gizmo sits when they are selected
Vec3 GetCentre( const PolygonMesh& mesh, const std::vector<u32>& positions );

// Note: A gizmo dragged from start to current moves things in the world. This is the same move for the model's own
// positions, which the world sees through pending
Matrix44 GetLocalMove( const Matrix44& start, const Matrix44& current, const Matrix44& pending );
} // namespace ModelSelection
