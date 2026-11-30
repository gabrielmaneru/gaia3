#pragma once

#include <core/types.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

// Note: Like Blender's edit modes, on the keys 1 to 5
enum class SelectionMode
{
	Vertex,
	Edge,
	Face,
	SubMesh,
	Mesh
};

constexpr int kSelectionModeCount = 5;

// Note: In pixels from the render target's top left
struct ScreenProjection
{
	Matrix44 modelViewProjection;
	rect     size = {};

	// Note: False for a point behind the camera
	bool Project( const Vec3& point, Vec2& outPixel ) const;
};

namespace ModelSelection
{
const char* GetModeName( SelectionMode mode );

u32 GetSubMeshIndex( const PolygonMesh& mesh, u32 polygonIndex );

// Note: kNoIndex when every vertex is behind the camera
u32 FindNearestVertex( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel );

// Note: False when no side is in front of the camera
bool FindNearestEdge( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel, PolygonEdge& outEdge );

u32 CountFacesAtVertex( const PolygonMesh& mesh, u32 positionIndex );

std::vector<u32> GetPolygonPositions( const PolygonMesh& mesh, u32 polygonIndex );

// Note: Only the sub-mesh's when subMeshIndex isn't -1
std::vector<u32> GetMeshPositions( const PolygonMesh& mesh, int subMeshIndex );

// Note: Only the sub-mesh's when subMeshIndex isn't -1
std::vector<u32> GetMeshPolygons( const PolygonMesh& mesh, int subMeshIndex );

// Note: Their normals change when the positions move
std::vector<u32> GetPolygonsAtPositions( const PolygonMesh& mesh, const std::vector<u32>& positions );

Vec3 GetCentre( const PolygonMesh& mesh, const std::vector<u32>& positions );

// Note: The gizmo's move in the world, as a move of the model's own positions seen through pending
Matrix44 GetLocalMove( const Matrix44& start, const Matrix44& current, const Matrix44& pending );
} // namespace ModelSelection
