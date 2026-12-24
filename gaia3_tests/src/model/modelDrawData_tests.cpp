#include "testHelpers.h"

#include <core/math/vectorTransforms.h>
#include <core/model/formats/objFile.h>
#include <core/model/modelDrawData.h>

#include <math.h>

namespace
{
template <typename UVFunction>
ModelDrawData MakeSquare( UVFunction uvOf )
{
	ModelDrawData data;
	data.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	data.normals.assign( 4, Vec3( 0.0f, 0.0f, 1.0f ) );
	for( const Vec3& position : data.positions )
	{
		data.uvs.push_back( uvOf( position ) );
	}
	data.indices = { 0, 1, 2, 0, 2, 3 };
	return data;
}

void ExpectNear( const Vec4& actual, const Vec4& expected )
{
	EXPECT_NEAR( actual.x, expected.x, 1e-5f );
	EXPECT_NEAR( actual.y, expected.y, 1e-5f );
	EXPECT_NEAR( actual.z, expected.z, 1e-5f );
	EXPECT_FLOAT_EQ( actual.w, expected.w );
}
} // namespace

TEST( ModelDrawDataTests, TangentsFollowTheTextureU )
{
	ModelDrawData data = MakeSquare( []( const Vec3& p ) { return Vec2( p.x, p.y ); } );

	data.ComputeTangents();

	ASSERT_EQ( data.tangents.size(), data.positions.size() );
	for( const Vec4& tangent : data.tangents )
	{
		ExpectNear( tangent, Vec4( 1.0f, 0.0f, 0.0f, 1.0f ) );
	}
}

TEST( ModelDrawDataTests, TangentsFollowARotatedTexture )
{
	// Note: U goes up the square and V to the left, which is a quarter turn
	ModelDrawData data = MakeSquare( []( const Vec3& p ) { return Vec2( p.y, 1.0f - p.x ); } );

	data.ComputeTangents();

	for( const Vec4& tangent : data.tangents )
	{
		ExpectNear( tangent, Vec4( 0.0f, 1.0f, 0.0f, 1.0f ) );
	}
}

TEST( ModelDrawDataTests, MirroredUVsFlipTheBitangent )
{
	// Note: U goes to the left, so V is on the other side of cross( normal, tangent )
	ModelDrawData data = MakeSquare( []( const Vec3& p ) { return Vec2( 1.0f - p.x, p.y ); } );

	data.ComputeTangents();

	for( const Vec4& tangent : data.tangents )
	{
		ExpectNear( tangent, Vec4( -1.0f, 0.0f, 0.0f, -1.0f ) );
	}
}

TEST( ModelDrawDataTests, SquashedUVsStillGiveATangentAlongTheSurface )
{
	ModelDrawData data = MakeSquare( []( const Vec3& ) { return Vec2( 0.5f, 0.5f ); } );

	data.ComputeTangents();

	for( const Vec4& tangent : data.tangents )
	{
		const Vec3 direction( tangent.x, tangent.y, tangent.z );
		EXPECT_NEAR( direction.LengthSq(), 1.0f, 1e-5f );
		EXPECT_NEAR( Dot( direction, Vec3( 0.0f, 0.0f, 1.0f ) ), 0.0f, 1e-5f );
	}
}

TEST( ModelDrawDataTests, TheEngineShapesGetTangentsAlongTheirSurface )
{
	for( const char* shape : { "cube", "tetrahedron", "octahedron", "icosahedron", "dodecahedron", "sphere", "cylinder", "capsule", "quad", "triangle", "plane" } )
	{
		ModelDefinition definition;
		ModelDrawData   data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + shape + ".obj", definition, data ) ) << shape;

		data.ComputeTangents();

		ASSERT_EQ( data.tangents.size(), data.positions.size() ) << shape;
		for( u64 i = 0; i < data.tangents.size(); ++i )
		{
			const Vec3 tangent( data.tangents[i].x, data.tangents[i].y, data.tangents[i].z );
			EXPECT_NEAR( tangent.LengthSq(), 1.0f, 1e-4f ) << shape;
			EXPECT_NEAR( Dot( tangent, Normalize( data.normals[i] ) ), 0.0f, 1e-4f ) << shape;
			EXPECT_FLOAT_EQ( fabsf( data.tangents[i].w ), 1.0f ) << shape;
		}
	}
}

TEST( ModelDrawDataTests, TheEngineShapesFaceTheirNormals )
{
	// Note: Otherwise culling would hide the side with the light
	for( const char* shape : { "cube", "tetrahedron", "octahedron", "icosahedron", "dodecahedron", "sphere", "cylinder", "capsule", "quad", "triangle", "plane" } )
	{
		ModelDefinition definition;
		ModelDrawData   data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + shape + ".obj", definition, data ) ) << shape;

		for( u64 i = 0; i + 2 < data.indices.size(); i += 3 )
		{
			const u32  a           = data.indices[i];
			const u32  b           = data.indices[i + 1];
			const u32  c           = data.indices[i + 2];
			const Vec3 faceNormal  = Cross( data.positions[b] - data.positions[a], data.positions[c] - data.positions[a] );
			const Vec3 storedTotal = data.normals[a] + data.normals[b] + data.normals[c];
			EXPECT_GT( Dot( faceNormal, storedTotal ), 0.0f ) << shape << " triangle " << i / 3;
		}
	}
}

TEST( ModelDrawDataTests, RoundShapesMeasureAsTheCollidersByDefault )
{
	const std::pair<const char*, float> kHeights[] = { { "sphere", 1.0f }, { "cylinder", 2.0f }, { "capsule", 2.0f } };
	for( const auto& [shape, height] : kHeights )
	{
		ModelDefinition definition;
		ModelDrawData   data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + shape + ".obj", definition, data ) ) << shape;

		const BoundingBox box = data.GetBoundingVolume();
		EXPECT_NEAR( box.min.DistanceSq( Vec3( -0.5f, -height * 0.5f, -0.5f ) ), 0.0f, 1e-8f ) << shape;
		EXPECT_NEAR( box.max.DistanceSq( Vec3( 0.5f, height * 0.5f, 0.5f ) ), 0.0f, 1e-8f ) << shape;
	}
}

TEST( ModelDrawDataTests, FlatShapesFaceTheViewerAndThePlaneFacesUp )
{
	// Note: The camera looks down -Z, so the flat shapes face +Z, like in glTF models
	for( const char* shape : { "quad", "triangle" } )
	{
		ModelDefinition definition;
		ModelDrawData   data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + shape + ".obj", definition, data ) ) << shape;
		for( const Vec3& normal : data.normals )
		{
			EXPECT_TRUE( normal == Vec3( 0.0f, 0.0f, 1.0f ) ) << shape;
		}
	}

	ModelDefinition planeDefinition;
	ModelDrawData   plane;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/plane.obj", planeDefinition, plane ) );
	for( const Vec3& normal : plane.normals )
	{
		EXPECT_TRUE( normal == Vec3::V_Up );
	}

	const BoundingBox boundingVolume = plane.GetBoundingVolume();
	EXPECT_TRUE( boundingVolume.min == Vec3( -0.5f, 0.0f, -0.5f ) );
	EXPECT_TRUE( boundingVolume.max == Vec3( 0.5f, 0.0f, 0.5f ) );
}

namespace
{
ModelDrawData MakeTwoMeshes()
{
	ModelDrawData data;
	// clang-format off
	data.positions = {
	    Vec3( 0.0f, 0.0f, 0.0f ),  Vec3( 1.0f, 0.0f, 0.0f ),  Vec3( 0.0f, 1.0f, 0.0f ),
	    Vec3( 2.0f, 0.0f, 0.0f ),  Vec3( 3.0f, 0.0f, 0.0f ),  Vec3( 2.0f, 0.0f, 1.0f ),
	    Vec3( -5.0f, 4.0f, 2.0f ), Vec3( -4.0f, 4.0f, 2.0f ), Vec3( -5.0f, 6.0f, 3.0f ),
	    Vec3( 100.0f, 100.0f, 100.0f ), // No triangle uses it
	};
	// clang-format on
	data.indices = { 0, 1, 2, 3, 4, 5, 6, 7, 8 };

	MeshData first;
	first.name      = "first";
	first.subMeshes = { SubMeshData{ 0, 3, "stone" }, SubMeshData{ 3, 3, "wood" } };

	MeshData second;
	second.name      = "second";
	second.subMeshes = { SubMeshData{ 6, 3, "metal" } };

	data.meshes = { first, second };
	return data;
}
} // namespace

TEST( ModelDrawDataTests, BoundingVolumeCoversTheVerticesTrianglesUse )
{
	const ModelDrawData data           = MakeTwoMeshes();
	const BoundingBox   boundingVolume = data.GetBoundingVolume();

	EXPECT_TRUE( boundingVolume.min == Vec3( -5.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( boundingVolume.max == Vec3( 3.0f, 6.0f, 3.0f ) );
	EXPECT_EQ( data.GetTriangleCount(), 3u );
}

TEST( ModelDrawDataTests, MeshAndSubMeshBoundingVolumes )
{
	const ModelDrawData data = MakeTwoMeshes();

	const BoundingBox first = data.Editor_GetMeshBoundingVolume( 0 );
	EXPECT_TRUE( first.min == Vec3( 0.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( first.max == Vec3( 3.0f, 1.0f, 1.0f ) );

	const BoundingBox wood = data.Editor_GetSubMeshBoundingVolume( 0, 1 );
	EXPECT_TRUE( wood.min == Vec3( 2.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( wood.max == Vec3( 3.0f, 0.0f, 1.0f ) );

	const BoundingBox second = data.Editor_GetMeshBoundingVolume( 1 );
	EXPECT_TRUE( second.min == Vec3( -5.0f, 4.0f, 2.0f ) );
	EXPECT_TRUE( second.max == Vec3( -4.0f, 6.0f, 3.0f ) );
}

TEST( ModelDrawDataTests, BoundingVolumesOutOfRangeAreEmpty )
{
	const ModelDrawData data = MakeTwoMeshes();

	EXPECT_TRUE( data.Editor_GetMeshBoundingVolume( 2 ).IsEmpty() );
	EXPECT_TRUE( data.Editor_GetSubMeshBoundingVolume( 1, 1 ).IsEmpty() );
	EXPECT_TRUE( ModelDrawData().GetBoundingVolume().IsEmpty() );

	ModelDrawData broken                     = data;
	broken.meshes[1].subMeshes[0].indexCount = 30;
	EXPECT_TRUE( broken.Editor_GetMeshBoundingVolume( 1 ).max == Vec3( -4.0f, 6.0f, 3.0f ) );
}
