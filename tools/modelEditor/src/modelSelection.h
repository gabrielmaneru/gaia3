#pragma once

#include "modelOperations.h"

#include <core/math/boundingBox.h>
#include <core/math/rasterizer.h>
#include <core/math/vector.h>
#include <core/model/polygonMesh.h>
#include <core/system/types.h>

#include <vector>

// Note: What a click selects in Edit mode, like in Blender, with the keys 1 to 4. Object mode selects whole meshes
enum class SelectionMode
{
	Vertex,
	Edge,
	Face,
	SubMesh
};

constexpr int kSelectionModeCount = 4;

// Note: The modes of Blender, and Tab changes between them. Object mode moves whole meshes and bones, and Edit mode moves vertices
enum class EditorMode
{
	Object,
	Edit
};

namespace ModelSelection
{
// Note: Only the positions that some face uses. With a depth map, only the ones that can be seen
std::vector<u32> FindPositionsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance );

// Note: The edges with some part in the rectangle. With a depth map, that part has to be seen, without counting the ends
std::vector<PolygonEdge> FindEdgesInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance );

// Note: The faces with some part in the rectangle, even when they are hidden. For the ones that can be seen, use the triangles of the depth map
std::vector<u32> FindPolygonsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area );

const char* GetModeName( SelectionMode mode );

u32 GetSubMeshIndex( const PolygonMesh& mesh, u32 polygonIndex );

// Note: Returns kNoIndex when every vertex is behind the camera
u32 FindNearestVertex( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel );

// Note: Returns false when every side is behind the camera
bool FindNearestEdge( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel, PolygonEdge& outEdge );

u32 CountFacesAtVertex( const PolygonMesh& mesh, u32 positionIndex );

std::vector<u32> GetPolygonPositions( const PolygonMesh& mesh, u32 polygonIndex );

// Note: Only the ones of a sub-mesh when subMeshIndex isn't -1
std::vector<u32> GetMeshPositions( const PolygonMesh& mesh, int subMeshIndex );

// Note: Only the ones of a sub-mesh when subMeshIndex isn't -1
std::vector<u32> GetMeshPolygons( const PolygonMesh& mesh, int subMeshIndex );

// Note: The polygons whose normals change when these positions move
std::vector<u32> GetPolygonsAtPositions( const PolygonMesh& mesh, const std::vector<u32>& positions );

Vec3 GetCenter( const PolygonMesh& mesh, const std::vector<u32>& positions );

} // namespace ModelSelection
