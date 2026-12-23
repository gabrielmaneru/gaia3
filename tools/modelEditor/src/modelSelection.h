#pragma once

#include "modelOperations.h"

#include <core/math/boundingBox.h>
#include <core/math/rasterizer.h>
#include <core/math/vector.h>
#include <core/model/polygonMesh.h>
#include <core/system/types.h>

#include <vector>

// Note: What a click picks in Edit mode, like Blender's, on the keys 1 to 4. Object mode picks whole meshes
enum class SelectionMode
{
	Vertex,
	Edge,
	Face,
	SubMesh
};

constexpr int kSelectionModeCount = 4;

// Note: Like Blender's, Tab switches. Object mode moves whole meshes and bones, Edit mode a mesh's vertices
enum class EditorMode
{
	Object,
	Edit
};

namespace ModelSelection
{
// Note: The positions faces use inside the rectangle, only those seen when depthMap isn't nullptr
std::vector<u32> FindPositionsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance );

// Note: Any part crossing the rectangle, seen there away from its ends when depthMap isn't nullptr
std::vector<PolygonEdge> FindEdgesInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance );

// Note: Any part inside the rectangle, seen or not. The seen ones are the depth map's triangles
std::vector<u32> FindPolygonsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area );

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

Vec3 GetCenter( const PolygonMesh& mesh, const std::vector<u32>& positions );

} // namespace ModelSelection
