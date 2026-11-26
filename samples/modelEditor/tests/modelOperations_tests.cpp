#include "modelOperations.h"

#include <gfx/modelData.h>
#include <gfx/polygonMesh.h>
#include <math/mathHelpers.h>
#include <math/transform.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <set>
#include <string>
#include <vector>

namespace
{
void AddPolygon( PolygonMesh& mesh, std::initializer_list<u32> positions, u32 meshIndex = 0, const std::string& slot = "", u32 normal = PolygonCorner::kNoIndex )
{
	Polygon polygon;
	polygon.firstCorner  = static_cast<u32>( mesh.corners.size() );
	polygon.cornerCount  = static_cast<u32>( positions.size() );
	polygon.mesh         = meshIndex;
	polygon.materialSlot = slot;
	for( const u32 position : positions )
	{
		mesh.corners.push_back( PolygonCorner{ position, PolygonCorner::kNoIndex, normal } );
	}
	mesh.polygons.push_back( polygon );
}

// Note: A cube two units across made of quads facing out, each with its own normal, as modelling tools write it
PolygonMesh MakeCube()
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, -1.0f ), Vec3( -1.0f, 1.0f, -1.0f ),
	                   Vec3( -1.0f, -1.0f, 1.0f ),  Vec3( 1.0f, -1.0f, 1.0f ),  Vec3( 1.0f, 1.0f, 1.0f ),  Vec3( -1.0f, 1.0f, 1.0f ) };
	mesh.normals   = { Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Vec3( -1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	mesh.meshNames = { "cube" };
	AddPolygon( mesh, { 0, 3, 2, 1 }, 0, "", 0 );
	AddPolygon( mesh, { 4, 5, 6, 7 }, 0, "", 1 );
	AddPolygon( mesh, { 0, 4, 7, 3 }, 0, "", 2 );
	AddPolygon( mesh, { 1, 2, 6, 5 }, 0, "", 3 );
	AddPolygon( mesh, { 0, 1, 5, 4 }, 0, "", 4 );
	AddPolygon( mesh, { 3, 7, 6, 2 }, 0, "", 5 );
	return mesh;
}

// Note: A six-sided cylinder, one unit tall: a hexagon cap at each end and six quads around
PolygonMesh MakeHexagonalPrism()
{
	PolygonMesh mesh;
	for( int ring = 0; ring < 2; ++ring )
	{
		for( int i = 0; i < 6; ++i )
		{
			const float angle = ToRadians( 60.0f * static_cast<float>( i ) );
			mesh.positions.push_back( Vec3( cosf( angle ), static_cast<float>( ring ), -sinf( angle ) ) );
		}
	}
	mesh.meshNames = { "cylinder" };
	AddPolygon( mesh, { 6, 7, 8, 9, 10, 11 } );
	AddPolygon( mesh, { 0, 5, 4, 3, 2, 1 } );
	for( u32 i = 0; i < 6; ++i )
	{
		const u32 next = ( i + 1 ) % 6;
		AddPolygon( mesh, { i, next, next + 6, i + 6 } );
	}
	return mesh;
}

// Note: Three meshes of one triangle each over their own positions, the first using two materials
PolygonMesh MakeThreeMeshes()
{
	PolygonMesh mesh;
	for( int i = 0; i < 4; ++i )
	{
		const float x = static_cast<float>( i ) * 10.0f;
		mesh.positions.insert( mesh.positions.end(), { Vec3( x, 0.0f, 0.0f ), Vec3( x + 1.0f, 0.0f, 0.0f ), Vec3( x, 1.0f, 0.0f ) } );
	}
	mesh.meshNames = { "first", "second", "third" };
	AddPolygon( mesh, { 0, 1, 2 }, 0, "stone" );
	AddPolygon( mesh, { 3, 4, 5 }, 0, "wood" );
	AddPolygon( mesh, { 6, 7, 8 }, 1, "stone" );
	AddPolygon( mesh, { 9, 10, 11 }, 2, "metal" );
	return mesh;
}

const Vec3& GetCornerNormal( const PolygonMesh& mesh, u64 polygonIndex, u32 corner )
{
	return mesh.normals[mesh.corners[mesh.polygons[polygonIndex].firstCorner + corner].normal];
}

const Vec3& GetCornerPosition( const PolygonMesh& mesh, u64 polygonIndex, u32 corner )
{
	return mesh.positions[mesh.corners[mesh.polygons[polygonIndex].firstCorner + corner].position];
}

// Note: The normal of a polygon from its first three corners, counter-clockwise seen from the front
Vec3 GetWindingNormal( const PolygonMesh& mesh, u64 polygonIndex )
{
	const Vec3& a = GetCornerPosition( mesh, polygonIndex, 0 );
	const Vec3& b = GetCornerPosition( mesh, polygonIndex, 1 );
	const Vec3& c = GetCornerPosition( mesh, polygonIndex, 2 );
	return Cross( b - a, c - a ).Normalized();
}

std::vector<std::string> GetBuiltMeshNames( const PolygonMesh& mesh )
{
	ModelData data;
	mesh.BuildModelData( data );

	std::vector<std::string> names;
	for( const MeshData& meshData : data.meshes )
	{
		names.push_back( meshData.name );
	}
	return names;
}
} // namespace

TEST( ModelOperationsTests, TransformMovesTurnsAndScalesThePositions )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::Transform( mesh, Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( 3.0f, -2.0f, -2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 7.0f, 2.0f, 2.0f ), 1e-5f ) );

	// Note: Normals stay unit length and keep their direction under even scale
	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, CentimetresToMetresAndBackKeepsTheModel )
{
	// Note: The Asset tab's Units buttons, a 200 cm cube becomes a 2 m one and back, with unit normals throughout
	PolygonMesh mesh = MakeCube();
	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 100.0f, 100.0f, 100.0f ) ).ToMatrix44() );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 100.0f, 100.0f, 100.0f ), 1e-3f ) );

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 0.01f, 0.01f, 0.01f ) ).ToMatrix44() );
	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( -1.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 1.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, UnevenScaleKeepsNormalsAtRightAnglesToTheSurface )
{
	// Note: A slope facing up and along +X at 45 degrees, stretched twice as wide, becomes a gentler slope
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( -1.0f, 1.0f, 0.0f ) };
	mesh.normals   = { Vec3( 1.0f, 1.0f, 0.0f ).Normalized() };
	mesh.meshNames = { "slope" };
	AddPolygon( mesh, { 0, 1, 2 }, 0, "", 0 );

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( mesh.normals[0], GetWindingNormal( mesh, 0 ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[0], Vec3( 0.5f, 1.0f, 0.0f ).Normalized(), 1e-5f ) );
}

TEST( ModelOperationsTests, MirroringKeepsFacesFacingOut )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( -1.0f, 1.0f, 1.0f ) ).ToMatrix44() );

	// Note: The winding's front agrees with the stored normals, and both point away from the centre
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		const Vec3  windingNormal = GetWindingNormal( mesh, polygon );
		const Vec3& storedNormal  = GetCornerNormal( mesh, polygon, 0 );
		EXPECT_GT( Dot( windingNormal, storedNormal ), 0.99f ) << "polygon " << polygon;
		EXPECT_GT( Dot( storedNormal, GetCornerPosition( mesh, polygon, 0 ) ), 0.0f ) << "polygon " << polygon;
	}
}

TEST( ModelOperationsTests, FlipFacesTurnsEveryFaceAround )
{
	PolygonMesh mesh   = MakeCube();
	const Vec3  before = GetWindingNormal( mesh, 5 );

	ModelOperations::FlipFaces( mesh );

	EXPECT_TRUE( IsClose( GetWindingNormal( mesh, 5 ), -before, 1e-5f ) );
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 5, 0 ), -Vec3::V_Up, 1e-5f ) );
	EXPECT_EQ( mesh.polygons[5].cornerCount, 4u );
}

TEST( ModelOperationsTests, AutoSmoothKeepsACubesEdgesHard )
{
	PolygonMesh mesh = MakeCube();
	mesh.normals.clear();
	for( PolygonCorner& corner : mesh.corners )
	{
		corner.normal = PolygonCorner::kNoIndex;
	}

	ModelOperations::AutoSmooth( mesh, 30.0f );

	// Note: Faces meet at 90 degrees, so every corner takes its own face's normal, one normal per face
	EXPECT_EQ( mesh.normals.size(), 6u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		for( u32 corner = 0; corner < 4; ++corner )
		{
			EXPECT_TRUE( IsClose( GetCornerNormal( mesh, polygon, corner ), GetWindingNormal( mesh, polygon ), 1e-5f ) );
		}
	}
}

TEST( ModelOperationsTests, AutoSmoothAtFullAngleRoundsACube )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::AutoSmooth( mesh, 180.0f );

	// Note: Every corner points away from the centre along the diagonal, one normal per position
	EXPECT_EQ( mesh.normals.size(), 8u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		for( u32 corner = 0; corner < 4; ++corner )
		{
			EXPECT_TRUE( IsClose( GetCornerNormal( mesh, polygon, corner ), GetCornerPosition( mesh, polygon, corner ).Normalized(), 1e-5f ) );
		}
	}
}

TEST( ModelOperationsTests, AutoSmoothRoundsACylinderAndKeepsItsCapsFlat )
{
	PolygonMesh mesh = MakeHexagonalPrism();

	// Note: The sides meet at 60 degrees and the caps at 90
	ModelOperations::AutoSmooth( mesh, 70.0f );

	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 0, 0 ), Vec3::V_Up, 1e-5f ) );
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 1, 0 ), -Vec3::V_Up, 1e-5f ) );

	// Note: A side's corner points straight out from the axis, shared with the side next to it
	const Vec3& sideNormal = GetCornerNormal( mesh, 2, 0 );
	EXPECT_TRUE( IsClose( sideNormal, Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_EQ( mesh.corners[mesh.polygons[2].firstCorner].normal, mesh.corners[mesh.polygons[7].firstCorner + 1].normal );
}

TEST( ModelOperationsTests, AutoSmoothOnlyChangesTheGivenPolygons )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::AutoSmooth( mesh, 180.0f, { 5 } );

	// Note: The top face rounds, the side keeps the file's flat normal
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 5, 0 ), GetCornerPosition( mesh, 5, 0 ).Normalized(), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 2, 0 ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, SmoothingSomeFacesMatchesSmoothingAll )
{
	// Note: Smoothing only a few faces, as a gizmo drag does, looks at their neighbours too, so they come out the same
	PolygonMesh all = MakeHexagonalPrism();
	ModelOperations::AutoSmooth( all, 70.0f );

	PolygonMesh some = MakeHexagonalPrism();
	ModelOperations::AutoSmooth( some, 70.0f, { 0, 3 } );

	for( const u64 polygon : { 0u, 3u } )
	{
		for( u32 corner = 0; corner < some.polygons[polygon].cornerCount; ++corner )
		{
			EXPECT_TRUE( IsClose( GetCornerNormal( some, polygon, corner ), GetCornerNormal( all, polygon, corner ), 1e-5f ) ) << "polygon " << polygon << " corner " << corner;
		}
	}

	// Note: The faces left alone keep having no normal
	EXPECT_EQ( some.corners[some.polygons[4].firstCorner].normal, PolygonCorner::kNoIndex );
}

TEST( ModelOperationsTests, MergingFlatFacesTurnsATriangulatedCubeIntoQuads )
{
	// Note: Each quad of the cube cut along a diagonal, with the face's UVs on both halves, as exporters write them
	const PolygonMesh quads = MakeCube();
	PolygonMesh       mesh;
	mesh.positions = quads.positions;
	mesh.normals   = quads.normals;
	mesh.uvs       = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( 1.0f, 1.0f ), Vec2( 0.0f, 1.0f ) };
	mesh.meshNames = quads.meshNames;
	for( const Polygon& quad : quads.polygons )
	{
		auto corner = [&]( u32 i ) { return PolygonCorner{ quads.corners[quad.firstCorner + i].position, i, quads.corners[quad.firstCorner + i].normal }; };
		for( const u32 third : { 2u, 3u } )
		{
			mesh.polygons.push_back( Polygon{ static_cast<u32>( mesh.corners.size() ), 3, 0, "" } );
			mesh.corners.insert( mesh.corners.end(), { corner( 0 ), corner( third - 1 ), corner( third ) } );
		}
	}
	ASSERT_EQ( mesh.polygons.size(), 12u );

	std::vector<u32> joined;
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f, {}, &joined ), 6u );

	ASSERT_EQ( mesh.polygons.size(), 6u );
	EXPECT_EQ( joined.size(), 6u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		EXPECT_EQ( mesh.polygons[polygon].cornerCount, 4u ) << "polygon " << polygon;
	}
	EXPECT_EQ( mesh.positions.size(), 8u );
	EXPECT_EQ( mesh.GetEdges().size(), 12u );

	// Note: Drawn again as triangles, the cube still has its 12
	ModelData data;
	mesh.BuildModelData( data );
	EXPECT_EQ( data.GetTriangleCount(), 12u );
}

TEST( ModelOperationsTests, MergingFlatFacesJoinsAFanIntoACap )
{
	// Note: The six-sided cylinder with its caps cut into fans of four triangles, its sides bend 60 degrees and stay
	PolygonMesh mesh = MakeHexagonalPrism();
	PolygonMesh fanned;
	fanned.positions = mesh.positions;
	fanned.meshNames = mesh.meshNames;
	for( u32 i = 1; i + 1 < 6; ++i )
	{
		AddPolygon( fanned, { 6, 6 + i, 7 + i } );
		AddPolygon( fanned, { 0, 6 - i, 5 - i } );
	}
	for( u64 side = 2; side < mesh.polygons.size(); ++side )
	{
		const Polygon& polygon = mesh.polygons[side];
		AddPolygon( fanned, { mesh.corners[polygon.firstCorner].position, mesh.corners[polygon.firstCorner + 1].position, mesh.corners[polygon.firstCorner + 2].position, mesh.corners[polygon.firstCorner + 3].position } );
	}

	EXPECT_EQ( ModelOperations::MergeFlatFaces( fanned, 1.0f, 30.0f ), 6u );

	ASSERT_EQ( fanned.polygons.size(), 8u );
	EXPECT_EQ( fanned.polygons[0].cornerCount, 6u );
	EXPECT_EQ( fanned.polygons[1].cornerCount, 6u );
	EXPECT_EQ( fanned.polygons[2].cornerCount, 4u );
	EXPECT_TRUE( IsClose( GetWindingNormal( fanned, 0 ), Vec3::V_Up, 1e-4f ) );
}

TEST( ModelOperationsTests, MergingFlatFacesKeepsBendsSeamsAndMaterials )
{
	// Note: Two triangles of a square, folded, split by a UV seam, or in different materials
	auto makeSquare = []( float foldHeight, u32 secondUV, const std::string& secondSlot ) {
		PolygonMesh mesh;
		mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, foldHeight ), Vec3( 0.0f, 1.0f, 0.0f ) };
		mesh.uvs       = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 1.0f ) };
		mesh.meshNames = { "square" };
		mesh.corners   = { PolygonCorner{ 0, 0 }, PolygonCorner{ 1, 0 }, PolygonCorner{ 3, 0 }, PolygonCorner{ 1, 0 }, PolygonCorner{ 2, 0 }, PolygonCorner{ 3, secondUV } };
		mesh.polygons  = { Polygon{ 0, 3, 0, "stone" }, Polygon{ 3, 3, 0, secondSlot } };
		return mesh;
	};

	PolygonMesh flat = makeSquare( 0.0f, 0, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( flat, 1.0f, 30.0f ), 1u );
	EXPECT_EQ( flat.polygons.size(), 1u );

	PolygonMesh folded = makeSquare( 1.0f, 0, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( folded, 1.0f, 30.0f ), 0u );

	PolygonMesh seam = makeSquare( 0.0f, 1, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( seam, 1.0f, 30.0f ), 0u );

	PolygonMesh materials = makeSquare( 0.0f, 0, "wood" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( materials, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( materials.polygons.size(), 2u );
}

namespace
{
// Note: True when every corner of the polygon turns the same way around up, so the fan draws it as it is
bool IsConvexAroundUp( const PolygonMesh& mesh, const Polygon& polygon )
{
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const Vec3& previous = mesh.positions[mesh.corners[polygon.firstCorner + ( i + polygon.cornerCount - 1 ) % polygon.cornerCount].position];
		const Vec3& current  = mesh.positions[mesh.corners[polygon.firstCorner + i].position];
		const Vec3& next     = mesh.positions[mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position];
		if( Dot( Cross( current - previous, next - current ), Vec3::V_Up ) < -1e-6f )
			return false;
	}
	return true;
}

// Note: The area the polygons cover, drawn as BuildModelData's fans
float GetFanArea( const PolygonMesh& mesh )
{
	float area = 0.0f;
	for( const Polygon& polygon : mesh.polygons )
	{
		const Vec3& origin = mesh.positions[mesh.corners[polygon.firstCorner].position];
		for( u32 i = 1; i + 1 < polygon.cornerCount; ++i )
		{
			const Vec3& b = mesh.positions[mesh.corners[polygon.firstCorner + i].position];
			const Vec3& c = mesh.positions[mesh.corners[polygon.firstCorner + i + 1].position];
			area += sqrtf( Cross( b - origin, c - origin ).LengthSq() ) * 0.5f;
		}
	}
	return area;
}

// Note: Flat squares on the ground, as two triangles each facing up, from a grid of which cells are filled
PolygonMesh MakeFlatSquares( const std::vector<std::string>& rows )
{
	PolygonMesh mesh;
	mesh.meshNames  = { "flat" };
	const u32 width = static_cast<u32>( rows[0].size() ) + 1;
	for( u32 z = 0; z <= rows.size(); ++z )
	{
		for( u32 x = 0; x < width; ++x )
		{
			mesh.positions.push_back( Vec3( static_cast<float>( x ), 0.0f, -static_cast<float>( z ) ) );
		}
	}
	for( u32 z = 0; z < rows.size(); ++z )
	{
		for( u32 x = 0; x + 1 < width; ++x )
		{
			if( rows[z][x] != '#' )
				continue;

			const u32 corner = z * width + x;
			AddPolygon( mesh, { corner, corner + 1, corner + width + 1 } );
			AddPolygon( mesh, { corner, corner + width + 1, corner + width } );
		}
	}
	return mesh;
}
} // namespace

TEST( ModelOperationsTests, MergingFlatFacesCutsConcaveShapesIntoConvexPieces )
{
	// Note: Three squares in an L. Joined they would make an L, which the fan can't draw, so they join into convex pieces
	PolygonMesh mesh = MakeFlatSquares( { "##", "#." } );
	ASSERT_EQ( mesh.polygons.size(), 6u );

	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_TRUE( IsConvexAroundUp( mesh, polygon ) );
	}
	EXPECT_NEAR( GetFanArea( mesh ), 3.0f, 1e-5f );
}

TEST( ModelOperationsTests, MergingFlatFacesJoinsARingAroundAHoleInPieces )
{
	// Note: Like a roof around a courtyard, one flat ring that can't be one polygon. It used to stay as it was
	PolygonMesh mesh = MakeFlatSquares( { "#####", "#...#", "#...#", "#####" } );
	ASSERT_EQ( mesh.polygons.size(), 28u );

	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_LE( mesh.polygons.size(), 4u );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_TRUE( IsConvexAroundUp( mesh, polygon ) );
	}
	EXPECT_NEAR( GetFanArea( mesh ), 14.0f, 1e-4f );
}

TEST( ModelOperationsTests, MergingFlatFacesKeepsMirroredTextures )
{
	// Note: Two squares side by side sharing the UVs along their middle side. With the texture running on across them
	// they join, mirrored at the middle, like Sponza's roof tiles, joining would stretch one texture across both
	auto makeSquares = []( bool bMirrored ) {
		PolygonMesh mesh;
		mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ),
		                   Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 2.0f, 0.0f, -1.0f ) };
		const float farU = bMirrored ? 0.0f : 2.0f;
		mesh.uvs         = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( farU, 0.0f ), Vec2( 0.0f, 1.0f ), Vec2( 1.0f, 1.0f ), Vec2( farU, 1.0f ) };
		mesh.meshNames   = { "squares" };
		mesh.corners     = { PolygonCorner{ 0, 0 }, PolygonCorner{ 1, 1 }, PolygonCorner{ 4, 4 }, PolygonCorner{ 3, 3 },
		                     PolygonCorner{ 1, 1 }, PolygonCorner{ 2, 2 }, PolygonCorner{ 5, 5 }, PolygonCorner{ 4, 4 } };
		mesh.polygons    = { Polygon{ 0, 4, 0, "" }, Polygon{ 4, 4, 0, "" } };
		return mesh;
	};

	PolygonMesh running = makeSquares( false );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( running, 1.0f, 30.0f ), 1u );
	EXPECT_EQ( running.polygons.size(), 1u );

	PolygonMesh mirrored = makeSquares( true );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mirrored, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( mirrored.polygons.size(), 2u );
}

TEST( ModelOperationsTests, MergingFlatFacesSmoothsJoinedFacesAgain )
{
	// Note: Two flat squares side by side, smooth shaded to lean at the middle side, like a wall whose normals were
	// averaged with the walls around it. They join, and the joined face's normals come from the faces as they are now
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ),
	                   Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 2.0f, 0.0f, -1.0f ) };
	mesh.normals   = { Vec3::V_Up, Vec3( 0.3f, 1.0f, 0.0f ).Normalized() };
	mesh.meshNames = { "squares" };
	mesh.corners   = { PolygonCorner{ 0, PolygonCorner::kNoIndex, 0 }, PolygonCorner{ 1, PolygonCorner::kNoIndex, 1 }, PolygonCorner{ 4, PolygonCorner::kNoIndex, 1 }, PolygonCorner{ 3, PolygonCorner::kNoIndex, 0 },
	                   PolygonCorner{ 1, PolygonCorner::kNoIndex, 1 }, PolygonCorner{ 2, PolygonCorner::kNoIndex, 0 }, PolygonCorner{ 5, PolygonCorner::kNoIndex, 0 }, PolygonCorner{ 4, PolygonCorner::kNoIndex, 1 } };
	mesh.polygons  = { Polygon{ 0, 4, 0, "" }, Polygon{ 4, 4, 0, "" } };

	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 1u );
	ASSERT_EQ( mesh.polygons.size(), 1u );
	for( u32 corner = 0; corner < mesh.polygons[0].cornerCount; ++corner )
	{
		EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 0, corner ), Vec3::V_Up, 1e-5f ) ) << "corner " << corner;
	}
	EXPECT_EQ( mesh.normals.size(), 1u );
}

TEST( ModelOperationsTests, MergingFlatFacesLeavesAModelWithoutNormalsWithout )
{
	PolygonMesh mesh = MakeFlatSquares( { "##" } );
	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_TRUE( mesh.normals.empty() );
}
TEST( ModelOperationsTests, MergingFlatFacesOfOneMeshLeavesTheOthers )
{
	// Note: Two squares side by side, as two triangles each, the second in its own mesh. Merging from the second mesh's
	// faces, as the Inspector does for a selected mesh, joins only those, and never across into the first
	PolygonMesh mesh = MakeFlatSquares( { "##" } );
	mesh.meshNames.push_back( "second" );
	mesh.polygons[2].mesh = 1;
	mesh.polygons[3].mesh = 1;

	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f, { 2, 3 } ), 1u );
	ASSERT_EQ( mesh.polygons.size(), 3u );
	EXPECT_EQ( mesh.polygons[0].cornerCount, 3u );
	EXPECT_EQ( mesh.polygons[1].cornerCount, 3u );
	EXPECT_EQ( mesh.polygons[2].cornerCount, 4u );
	EXPECT_EQ( mesh.polygons[2].mesh, 1u );
}

TEST( ModelOperationsTests, MergingFlatFacesDoesNotCreepAlongAGentleCurve )
{
	// Note: Faces each bending half a degree from the last, within one degree of their neighbours but not of the start
	PolygonMesh mesh;
	mesh.meshNames = { "curve" };
	Vec3 point     = Vec3::V_Zero;
	for( u32 i = 0; i <= 6; ++i )
	{
		mesh.positions.push_back( point );
		mesh.positions.push_back( point + Vec3( 0.0f, 0.0f, -1.0f ) );
		const float angle = ToRadians( 0.5f * static_cast<float>( i ) );
		point += Vec3( cosf( angle ), sinf( angle ), 0.0f );
	}
	for( u32 i = 0; i < 6; ++i )
	{
		AddPolygon( mesh, { i * 2, i * 2 + 2, i * 2 + 3, i * 2 + 1 } );
	}

	ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f );

	// Note: The first face and the last bend by 2.5 degrees, they can't end up in one polygon
	EXPECT_GE( mesh.polygons.size(), 2u );
}

TEST( ModelOperationsTests, MergingFlatFacesCanJoinJustOneGroup )
{
	// Note: Two squares apart, each as two triangles, only the second one's group is asked for
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ),
	                   Vec3( 5.0f, 0.0f, 0.0f ), Vec3( 6.0f, 0.0f, 0.0f ), Vec3( 6.0f, 1.0f, 0.0f ), Vec3( 5.0f, 1.0f, 0.0f ) };
	mesh.meshNames = { "squares" };
	AddPolygon( mesh, { 0, 1, 2 } );
	AddPolygon( mesh, { 0, 2, 3 } );
	AddPolygon( mesh, { 4, 5, 6 } );
	AddPolygon( mesh, { 4, 6, 7 } );

	std::vector<u32> joined;
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f, { 3 }, &joined ), 1u );

	ASSERT_EQ( mesh.polygons.size(), 3u );
	EXPECT_EQ( joined, ( std::vector<u32>{ 2 } ) );
	EXPECT_EQ( mesh.polygons[2].cornerCount, 4u );
	EXPECT_EQ( mesh.polygons[0].cornerCount, 3u );
}

TEST( ModelOperationsTests, TriangulatingACubeCutsEachQuadInTwo )
{
	PolygonMesh mesh = MakeCube();
	ModelData   before;
	mesh.BuildModelData( before );

	std::vector<u32> firstTriangles;
	EXPECT_EQ( ModelOperations::Triangulate( mesh, {}, &firstTriangles ), 6u );

	ASSERT_EQ( mesh.polygons.size(), 12u );
	EXPECT_EQ( firstTriangles, ( std::vector<u32>{ 0, 2, 4, 6, 8, 10 } ) );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_EQ( polygon.cornerCount, 3u );
	}
	EXPECT_EQ( mesh.positions.size(), 8u );

	// Note: Cut the same way drawing cut it, so what is drawn doesn't change at all
	ModelData after;
	mesh.BuildModelData( after );
	EXPECT_EQ( after.indices, before.indices );
	EXPECT_EQ( after.positions.size(), before.positions.size() );

	// Note: Corners keep their normals, each triangle the normal of its quad
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 10, 0 ), Vec3::V_Up, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 11, 2 ), Vec3::V_Up, 1e-6f ) );
}

TEST( ModelOperationsTests, TriangulatingOneFaceLeavesTheRest )
{
	PolygonMesh mesh = MakeHexagonalPrism();

	std::vector<u32> firstTriangles;
	EXPECT_EQ( ModelOperations::Triangulate( mesh, { 1 }, &firstTriangles ), 3u );

	// Note: The second cap becomes four triangles where it was, the first cap and the sides stay
	ASSERT_EQ( mesh.polygons.size(), 11u );
	EXPECT_EQ( firstTriangles, ( std::vector<u32>{ 1 } ) );
	EXPECT_EQ( mesh.polygons[0].cornerCount, 6u );
	for( u64 triangle = 1; triangle <= 4; ++triangle )
	{
		EXPECT_EQ( mesh.polygons[triangle].cornerCount, 3u );
		EXPECT_EQ( mesh.corners[mesh.polygons[triangle].firstCorner].position, 0u );
	}
	EXPECT_EQ( mesh.polygons[5].cornerCount, 4u );
}

TEST( ModelOperationsTests, TriangulatingTrianglesChangesNothing )
{
	PolygonMesh mesh = MakeThreeMeshes();

	EXPECT_EQ( ModelOperations::Triangulate( mesh ), 0u );
	EXPECT_EQ( mesh.polygons.size(), 4u );
}

TEST( ModelOperationsTests, MergingFlatFacesUndoesTriangulating )
{
	PolygonMesh mesh = MakeCube();
	ModelOperations::Triangulate( mesh );

	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 6u );
	ASSERT_EQ( mesh.polygons.size(), 6u );
	EXPECT_EQ( mesh.polygons[0].cornerCount, 4u );
}

TEST( ModelOperationsTests, MergeByDistanceJoinsASeam )
{
	// Note: Two quads side by side whose shared side was written twice, as some exporters do
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ),
	                   Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 1.0f, 1.00001f, 0.0f ) };
	mesh.meshNames = { "strip" };
	AddPolygon( mesh, { 0, 1, 2, 3 } );
	AddPolygon( mesh, { 4, 5, 6, 7 } );
	ASSERT_EQ( mesh.GetEdges().size(), 8u );

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.001f, 30.0f ), 2u );

	EXPECT_EQ( mesh.positions.size(), 6u );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( mesh.GetEdges().size(), 7u );

	// Note: The faces around the seam got normals, which they had none of
	EXPECT_TRUE( IsClose( GetCornerNormal( mesh, 1, 0 ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, MergeByDistanceDropsFacesThatCollapse )
{
	PolygonMesh mesh = MakeThreeMeshes();
	mesh.positions[11] = mesh.positions[10];

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.001f, 30.0f ), 1u );

	// Note: The third mesh's only face is a line now, so it and the mesh are gone
	EXPECT_EQ( mesh.polygons.size(), 3u );
	EXPECT_EQ( mesh.meshNames, ( std::vector<std::string>{ "first", "second" } ) );
	EXPECT_EQ( mesh.positions.size(), 9u );
}

TEST( ModelOperationsTests, MergeByDistanceLeavesFarPointsAlone )
{
	PolygonMesh mesh = MakeCube();

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.5f, 30.0f ), 0u );
	EXPECT_EQ( mesh.positions.size(), 8u );
}

TEST( ModelOperationsTests, RemoveUnusedDropsEveryUnusedStream )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( 9.0f, 9.0f, 9.0f ), Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	mesh.uvs       = { Vec2( 9.0f, 9.0f ), Vec2( 0.5f, 0.5f ) };
	mesh.normals   = { Vec3::V_Up, Vec3( 0.0f, 0.0f, 1.0f ) };
	mesh.meshNames = { "triangle" };
	AddPolygon( mesh, { 1, 2, 3 }, 0, "", 1 );
	for( PolygonCorner& corner : mesh.corners )
	{
		corner.uv = 1;
	}

	EXPECT_EQ( ModelOperations::RemoveUnused( mesh ), 3u );

	EXPECT_EQ( mesh.positions.size(), 3u );
	EXPECT_EQ( mesh.uvs.size(), 1u );
	EXPECT_EQ( mesh.normals.size(), 1u );
	EXPECT_EQ( mesh.corners[0].position, 0u );
	EXPECT_EQ( mesh.corners[0].uv, 0u );
	EXPECT_TRUE( mesh.normals[mesh.corners[0].normal] == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_EQ( ModelOperations::RemoveUnused( mesh ), 0u );
}

TEST( ModelOperationsTests, SubMeshesFollowTheOrderMaterialsFirstAppear )
{
	const PolygonMesh mesh = MakeThreeMeshes();

	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 0 ), ( std::vector<std::string>{ "stone", "wood" } ) );
	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 2 ), ( std::vector<std::string>{ "metal" } ) );
}

TEST( ModelOperationsTests, RenamingChangesOnlyTheName )
{
	PolygonMesh mesh = MakeThreeMeshes();

	EXPECT_TRUE( ModelOperations::RenameMesh( mesh, 1, "middle" ) );
	EXPECT_EQ( mesh.meshNames, ( std::vector<std::string>{ "first", "middle", "third" } ) );

	EXPECT_FALSE( ModelOperations::RenameMesh( mesh, 1, "middle" ) );
	EXPECT_FALSE( ModelOperations::RenameMesh( mesh, 5, "missing" ) );
}

TEST( ModelOperationsTests, DeletingAMeshDropsItsFacesAndPositions )
{
	PolygonMesh mesh = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::DeleteMesh( mesh, 0 ) );

	EXPECT_EQ( mesh.meshNames, ( std::vector<std::string>{ "second", "third" } ) );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( mesh.positions.size(), 6u );
	EXPECT_EQ( mesh.polygons[0].mesh, 0u );
	EXPECT_TRUE( GetCornerPosition( mesh, 0, 0 ) == Vec3( 20.0f, 0.0f, 0.0f ) );

	// Note: Mesh indices keep matching the drawing data
	EXPECT_EQ( GetBuiltMeshNames( mesh ), mesh.meshNames );
	EXPECT_FALSE( ModelOperations::DeleteMesh( mesh, 5 ) );
}

TEST( ModelOperationsTests, MergingJoinsSubMeshesOfTheSameMaterial )
{
	PolygonMesh mesh = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::MergeMeshes( mesh, 0, 1 ) );

	EXPECT_EQ( mesh.meshNames, ( std::vector<std::string>{ "first", "third" } ) );
	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 0 ), ( std::vector<std::string>{ "stone", "wood" } ) );

	ModelData data;
	mesh.BuildModelData( data );
	EXPECT_EQ( data.meshes[0].subMeshes[0].indexCount, 6u );

	EXPECT_FALSE( ModelOperations::MergeMeshes( mesh, 0, 0 ) );
	EXPECT_FALSE( ModelOperations::MergeMeshes( mesh, 0, 9 ) );
}

TEST( ModelOperationsTests, SplittingMovesASubMeshIntoItsOwnMesh )
{
	PolygonMesh mesh = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::SplitSubMesh( mesh, 0, 1 ) );

	EXPECT_EQ( mesh.meshNames, ( std::vector<std::string>{ "first", "first_wood", "second", "third" } ) );
	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 1 ), ( std::vector<std::string>{ "wood" } ) );
	EXPECT_EQ( mesh.polygons[2].mesh, 2u );
	EXPECT_EQ( GetBuiltMeshNames( mesh ), mesh.meshNames );

	// Note: A mesh with one sub-mesh is already on its own
	EXPECT_FALSE( ModelOperations::SplitSubMesh( mesh, 1, 0 ) );
}

TEST( ModelOperationsTests, ChangingTheMaterialJoinsAnotherSubMeshUsingIt )
{
	PolygonMesh mesh = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( mesh, 0, 1, "stone" ) );
	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 0 ), ( std::vector<std::string>{ "stone" } ) );

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( mesh, 2, 0, "" ) );
	EXPECT_EQ( ModelOperations::GetSubMeshSlots( mesh, 2 ), ( std::vector<std::string>{ "" } ) );

	EXPECT_FALSE( ModelOperations::SetMaterialSlot( mesh, 2, 0, "" ) );
	EXPECT_FALSE( ModelOperations::SetMaterialSlot( mesh, 0, 4, "wood" ) );
}
