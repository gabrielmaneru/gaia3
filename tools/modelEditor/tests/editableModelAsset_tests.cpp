#include "colliderOperations.h"
#include "editableModelAsset.h"
#include "modelOperations.h"
#include "testAsserts.h"

#include <gfx/model/polygonPrimitives.h>
#include <math/boundingBox.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace
{
BoundingBox GetBounds( const PolygonMesh& mesh )
{
	BoundingBox bounds;
	for( const Vec3& position : mesh.positions )
	{
		bounds.Add( position );
	}
	return bounds;
}

// Note: A cube, then a cylinder, both primitives
EditableModelAsset MakeTwoPrimitives()
{
	EditableModelAsset asset;
	for( const PrimitiveShape shape : { PrimitiveShape::Cube, PrimitiveShape::Cylinder } )
	{
		const PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
		asset.AddMesh( PolygonPrimitives::GetName( shape ), PolygonPrimitives::Make( parameters ), Matrix44(), parameters );
	}
	return asset;
}
} // namespace

TEST( EditableModelAssetTests, ALoadedModelStartsWithPlainShownMeshes )
{
	ModelAsset loaded;
	loaded.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );

	const EditableModelAsset asset( loaded );
	ASSERT_EQ( asset.meshStates.size(), 1u );
	EXPECT_FALSE( asset.meshStates[0].bHidden );
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::None );
}

TEST( EditableModelAssetTests, ChangingAPrimitivesSizesMakesItAgainWithItsMaterial )
{
	EditableModelAsset asset = MakeTwoPrimitives();
	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.meshes[0].geometry, 0, "wood" ) );

	PrimitiveParameters parameters = asset.meshStates[0].primitive;
	parameters.size                = Vec3( 4.0f, 1.0f, 1.0f );
	ASSERT_TRUE( asset.SetPrimitive( 0, parameters ) );
	EXPECT_TRUE( GetBounds( asset.meshes[0].geometry ).max == Vec3( 2.0f, 0.5f, 0.5f ) );
	EXPECT_TRUE( asset.meshes[0].geometry.GetMaterialSlots() == std::vector<std::string>{ "wood" } );
	EXPECT_TRUE( asset.meshStates[0].primitive.size == parameters.size );

	// Note: Sizes it can't be made with change nothing
	PrimitiveParameters flat = parameters;
	flat.size.y              = 0.0f;
	EXPECT_FALSE( asset.SetPrimitive( 0, flat ) );
	EXPECT_TRUE( asset.meshStates[0].primitive.size == parameters.size );
}

TEST( EditableModelAssetTests, MakingAMeshEditableLeavesTheOthersPrimitives )
{
	EditableModelAsset asset = MakeTwoPrimitives();

	asset.MakeEditable( 1 );
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::Cube );
	EXPECT_EQ( asset.meshStates[1].primitive.shape, PrimitiveShape::None );

	asset.MakeAllEditable();
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::None );
}

TEST( EditableModelAssetTests, MeshStatesFollowTheirMeshesWhenMeshesComeAndGo )
{
	EditableModelAsset asset = MakeTwoPrimitives();
	asset.meshStates[1].bHidden = true;

	// Note: Deleting the cube's bone moves the cylinder first, its state with it
	ASSERT_TRUE( asset.DeleteBone( asset.meshes[0].bone ) );
	ASSERT_EQ( asset.meshes.size(), 1u );
	ASSERT_EQ( asset.meshStates.size(), 1u );
	EXPECT_TRUE( asset.meshStates[0].bHidden );
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::Cylinder );

	// Note: Splitting changes the mesh it leaves, so neither is a primitive any more
	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.meshes[0].geometry, 0, "wood" ) );
	asset.meshes[0].geometry.polygons[0].materialSlot = "metal";
	ASSERT_NE( asset.SplitSubMesh( 0, 1 ), ModelAsset::kNoIndex );
	ASSERT_EQ( asset.meshStates.size(), 2u );
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::None );
	EXPECT_EQ( asset.meshStates[1].primitive.shape, PrimitiveShape::None );
	EXPECT_TRUE( asset.meshStates[1].bHidden );
}

TEST( EditableModelAssetTests, TheColliderFollowsTheModel )
{
	EditableModelAsset asset;
	asset.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44(), PrimitiveParameters() );
	ColliderPiece piece;
	piece.settings.meshes = { "Cube" };
	piece.hull            = ConvexHull( asset.meshes[0].geometry.positions );
	asset.collider.push_back( piece );

	ASSERT_TRUE( asset.RenameBone( asset.meshes[0].bone, "Box" ) );
	EXPECT_EQ( asset.meshes[0].name, "Box" );
	EXPECT_TRUE( asset.collider[0].settings.meshes == std::vector<std::string>{ "Box" } );

	asset.Transform( MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) * MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) ) );
	const BoundingBox bounds = asset.collider[0].hull.GetBounds();
	EXPECT_TRUE( IsClose( bounds.min, Vec3( 3.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( bounds.max, Vec3( 7.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ConvexHull( ColliderOperations::GetModelPoints( asset, { "Box" } ) ).GetBounds().min, bounds.min, 1e-5f ) );
}

TEST( EditableModelAssetTests, JoiningKeepsTheOtherMeshesStatesAndMakesTheTargetPlain )
{
	EditableModelAsset asset = MakeTwoPrimitives();
	asset.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44() );
	asset.meshStates[2].bHidden = true;

	const u32 joined = asset.JoinMeshes( 0, { 1 } );
	ASSERT_EQ( joined, 0u );
	ASSERT_EQ( asset.meshes.size(), 2u );
	ASSERT_EQ( asset.meshStates.size(), 2u );
	EXPECT_EQ( asset.meshStates[0].primitive.shape, PrimitiveShape::None );
	EXPECT_TRUE( asset.meshStates[1].bHidden );
	EXPECT_EQ( asset.JoinMeshes( 0, {} ), ModelAsset::kNoIndex );
	EXPECT_EQ( asset.meshStates.size(), 2u );
}
