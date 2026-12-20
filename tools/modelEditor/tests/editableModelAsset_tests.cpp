#include "colliderOperations.h"
#include "editableModelAsset.h"
#include "modelOperations.h"
#include "testAsserts.h"

#include <gfx/model/polygonPrimitives.h>
#include <gfx/model/utils/fbxFile.h>
#include <math/boundingBox.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/colliderAsset.h>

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
	EditableModelAsset asset    = MakeTwoPrimitives();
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
	ColliderShape shape;
	shape.Editor_settings.meshes = { "Cube" };
	shape.hull                   = ConvexHull( asset.meshes[0].geometry.positions );
	ColliderBody& body           = asset.collider.bodies.emplace_back();
	body.shapes.push_back( shape );
	body.bone             = asset.meshes[0].bone;
	body.Editor_boneLabel = "Cube";

	ASSERT_TRUE( asset.RenameBone( asset.meshes[0].bone, "Box" ) );
	EXPECT_EQ( asset.meshes[0].name, "Box" );
	EXPECT_TRUE( body.shapes[0].Editor_settings.meshes == std::vector<std::string>{ "Box" } );
	EXPECT_EQ( body.Editor_boneLabel, "Box" );

	asset.Transform( MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) * MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) ) );
	const BoundingBox bounds = body.shapes[0].hull.GetBounds();
	EXPECT_TRUE( IsClose( bounds.min, Vec3( 3.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( bounds.max, Vec3( 7.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ConvexHull( ColliderOperations::GetModelPoints( asset, { "Box" } ) ).GetBounds().min, bounds.min, 1e-5f ) );
}

TEST( EditableModelAssetTests, TurningAroundTakesTheBonesTheSkinAndTheCollider )
{
	EditableModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( LABS_ASSETS_PATH "models/humanoid.fbx", asset ) );
	ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "colliders/humanoid.collider", asset.collider ) );
	const ColliderData before = asset.collider;
	const u32          hand   = asset.FindBone( "Hand.L" );
	ModelData          modelBefore;
	asset.BuildModelData( modelBefore );
	const Vec3 handBefore( asset.GetBoneMatrix( hand ).col[3] );

	asset.TurnAround();
	ModelData model;
	asset.BuildModelData( model );
	auto turned = []( const Vec3& point ) { return Vec3( -point.x, point.y, -point.z ); };
	EXPECT_TRUE( IsClose( Vec3( asset.GetBoneMatrix( hand ).col[3] ), turned( handBefore ), 1e-5f ) );
	ASSERT_EQ( model.positions.size(), modelBefore.positions.size() );
	for( u64 i = 0; i < model.positions.size(); ++i )
	{
		ASSERT_TRUE( IsClose( model.positions[i], turned( modelBefore.positions[i] ), 1e-5f ) );
	}

	// Note: At rest its skin has to leave each vertex where the model has it
	MatrixPalette pose;
	for( const MatrixPaletteData::Entry& entry : model.palette.entries )
	{
		pose.matrices.push_back( asset.GetBoneMatrix( entry.bone ) * entry.offset );
	}
	EXPECT_TRUE( IsClose( TransformPoint( pose.matrices[model.boneIndices[0][0]], model.positions[0] ), model.positions[0], 1e-5f ) );

	for( u64 i = 0; i < before.bodies.size(); ++i )
	{
		const ColliderShape& shape = asset.collider.bodies[i].shapes[0];
		EXPECT_TRUE( IsClose( shape.pose.position, turned( before.bodies[i].shapes[0].pose.position ), 1e-5f ) );
		EXPECT_TRUE( IsClose( shape.size, before.bodies[i].shapes[0].size, 1e-5f ) );
	}
	for( u64 i = 0; i < before.joints.size(); ++i )
	{
		const ColliderJoint& joint = asset.collider.joints[i];
		EXPECT_TRUE( IsClose( joint.place.position, turned( before.joints[i].place.position ), 1e-5f ) );
		EXPECT_TRUE( IsClose( joint.place.rotation.Rotate( Vec3::V_Right ), turned( before.joints[i].place.rotation.Rotate( Vec3::V_Right ) ), 1e-5f ) );
		EXPECT_FLOAT_EQ( joint.lowest, before.joints[i].lowest );
	}

	// Note: Twice is as it was
	asset.TurnAround();
	EXPECT_TRUE( Vec3( asset.GetBoneMatrix( hand ).col[3] ) == handBefore );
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
