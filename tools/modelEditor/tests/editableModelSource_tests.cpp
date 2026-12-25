#include "colliderOperations.h"
#include "editableModelSource.h"
#include "modelOperations.h"
#include "polygonPrimitives.h"
#include "testAsserts.h"

#include <core/math/boundingBox.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/physics/colliderAsset.h>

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

// Note: A cube and a cylinder, both primitives
EditableModelSource MakeTwoPrimitives()
{
	EditableModelSource source;
	for( const PrimitiveShape shape : { PrimitiveShape::Cube, PrimitiveShape::Cylinder } )
	{
		const PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
		source.AddMesh( PolygonPrimitives::GetName( shape ), PolygonPrimitives::Make( parameters ), Matrix44(), parameters );
	}
	return source;
}
} // namespace

TEST( EditableModelSourceTests, ALoadedModelStartsWithPlainShownMeshes )
{
	ModelSource loaded;
	loaded.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );

	const EditableModelSource source( loaded );
	ASSERT_EQ( source.meshStates.size(), 1u );
	EXPECT_FALSE( source.meshStates[0].bHidden );
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::None );
}

TEST( EditableModelSourceTests, ChangingAPrimitivesSizesMakesItAgainWithItsMaterial )
{
	EditableModelSource source = MakeTwoPrimitives();
	ASSERT_TRUE( ModelOperations::SetMaterialSlot( source.meshes[0].geometry, 0, "wood" ) );

	PrimitiveParameters parameters = source.meshStates[0].primitive;
	parameters.size                = Vec3( 4.0f, 1.0f, 1.0f );
	ASSERT_TRUE( source.SetPrimitive( 0, parameters ) );
	EXPECT_TRUE( GetBounds( source.meshes[0].geometry ).max == Vec3( 2.0f, 0.5f, 0.5f ) );
	EXPECT_TRUE( source.meshes[0].geometry.GetMaterialSlots() == std::vector<std::string>{ "wood" } );
	EXPECT_TRUE( source.meshStates[0].primitive.size == parameters.size );

	// Note: Sizes that aren't valid don't change anything
	PrimitiveParameters flat = parameters;
	flat.size.y              = 0.0f;
	EXPECT_FALSE( source.SetPrimitive( 0, flat ) );
	EXPECT_TRUE( source.meshStates[0].primitive.size == parameters.size );
}

TEST( EditableModelSourceTests, MakingAMeshEditableLeavesTheOthersPrimitives )
{
	EditableModelSource source = MakeTwoPrimitives();

	source.MakeEditable( 1 );
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::Cube );
	EXPECT_EQ( source.meshStates[1].primitive.shape, PrimitiveShape::None );

	source.MakeAllEditable();
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::None );
}

TEST( EditableModelSourceTests, MeshStatesFollowTheirMeshesWhenMeshesComeAndGo )
{
	EditableModelSource source   = MakeTwoPrimitives();
	source.meshStates[1].bHidden = true;

	// Note: Deleting the bone of the cube makes the cylinder the first mesh, and its state moves with it
	ASSERT_TRUE( source.DeleteBone( source.meshes[0].bone ) );
	ASSERT_EQ( source.meshes.size(), 1u );
	ASSERT_EQ( source.meshStates.size(), 1u );
	EXPECT_TRUE( source.meshStates[0].bHidden );
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::Cylinder );

	// Note: Splitting also changes the original mesh, so none of the two is a primitive
	ASSERT_TRUE( ModelOperations::SetMaterialSlot( source.meshes[0].geometry, 0, "wood" ) );
	source.meshes[0].geometry.polygons[0].materialSlot = "metal";
	ASSERT_NE( source.SplitSubMesh( 0, 1 ), ModelSource::kNoIndex );
	ASSERT_EQ( source.meshStates.size(), 2u );
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::None );
	EXPECT_EQ( source.meshStates[1].primitive.shape, PrimitiveShape::None );
	EXPECT_TRUE( source.meshStates[1].bHidden );
}

TEST( EditableModelSourceTests, TheColliderFollowsTheModel )
{
	EditableModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44(), PrimitiveParameters() );
	ColliderShape shape;
	shape.Editor_settings.meshes = { "Cube" };
	shape.hull                   = ConvexHull( source.meshes[0].geometry.positions );
	ColliderBody& body           = source.collider.bodies.emplace_back();
	body.shapes.push_back( shape );
	body.bone             = source.meshes[0].bone;
	body.Editor_boneLabel = "Cube";

	ASSERT_TRUE( source.RenameBone( source.meshes[0].bone, "Box" ) );
	EXPECT_EQ( source.meshes[0].name, "Box" );
	EXPECT_TRUE( body.shapes[0].Editor_settings.meshes == std::vector<std::string>{ "Box" } );
	EXPECT_EQ( body.Editor_boneLabel, "Box" );

	source.Transform( MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) * MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) ) );
	const BoundingBox bounds = body.shapes[0].hull.GetBounds();
	EXPECT_TRUE( IsClose( bounds.min, Vec3( 3.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( bounds.max, Vec3( 7.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ConvexHull( ColliderOperations::GetModelPoints( source, { "Box" } ) ).GetBounds().min, bounds.min, 1e-5f ) );
}

TEST( EditableModelSourceTests, TurningAroundTakesTheBonesTheSkinAndTheCollider )
{
	EditableModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", source ) );
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.collider", source.collider ) );
	const ColliderData before = source.collider;
	const u32          hand   = source.FindBone( "Hand.L" );
	ModelDefinition    modelBeforeDefinition;
	ModelDrawData      modelBefore;
	source.Build( modelBeforeDefinition, modelBefore );
	const Vec3 handBefore( source.GetBoneMatrix( hand ).col[3] );

	source.TurnAround();
	ModelDefinition definition;
	ModelDrawData   model;
	source.Build( definition, model );
	auto turned = []( const Vec3& point ) { return Vec3( -point.x, point.y, -point.z ); };
	EXPECT_TRUE( IsClose( Vec3( source.GetBoneMatrix( hand ).col[3] ), turned( handBefore ), 1e-5f ) );
	ASSERT_EQ( model.positions.size(), modelBefore.positions.size() );
	for( u64 i = 0; i < model.positions.size(); ++i )
	{
		ASSERT_TRUE( IsClose( model.positions[i], turned( modelBefore.positions[i] ), 1e-5f ) );
	}

	// Note: At rest, the skin has to leave each vertex where the model has it
	MatrixPalette pose;
	for( const MatrixPaletteData::Entry& entry : definition.palette.entries )
	{
		pose.matrices.push_back( source.GetBoneMatrix( entry.bone ) * entry.offset );
	}
	EXPECT_TRUE( IsClose( TransformPoint( pose.matrices[model.boneIndices[0][0]], model.positions[0] ), model.positions[0], 1e-5f ) );

	for( u64 i = 0; i < before.bodies.size(); ++i )
	{
		const ColliderShape& shape = source.collider.bodies[i].shapes[0];
		EXPECT_TRUE( IsClose( shape.pose.position, turned( before.bodies[i].shapes[0].pose.position ), 1e-5f ) );
		EXPECT_TRUE( IsClose( shape.size, before.bodies[i].shapes[0].size, 1e-5f ) );
	}
	for( u64 i = 0; i < before.joints.size(); ++i )
	{
		const ColliderJoint& joint = source.collider.joints[i];
		EXPECT_TRUE( IsClose( joint.place.position, turned( before.joints[i].place.position ), 1e-5f ) );
		EXPECT_TRUE( IsClose( joint.place.rotation.Rotate( Vec3::V_Right ), turned( before.joints[i].place.rotation.Rotate( Vec3::V_Right ) ), 1e-5f ) );
		EXPECT_FLOAT_EQ( joint.lowest, before.joints[i].lowest );
	}

	// Note: Turning twice gives the original back
	source.TurnAround();
	EXPECT_TRUE( Vec3( source.GetBoneMatrix( hand ).col[3] ) == handBefore );
}

TEST( EditableModelSourceTests, JoiningKeepsTheOtherMeshesStatesAndMakesTheTargetPlain )
{
	EditableModelSource source = MakeTwoPrimitives();
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44() );
	source.meshStates[2].bHidden = true;

	const u32 joined = source.JoinMeshes( 0, { 1 } );
	ASSERT_EQ( joined, 0u );
	ASSERT_EQ( source.meshes.size(), 2u );
	ASSERT_EQ( source.meshStates.size(), 2u );
	EXPECT_EQ( source.meshStates[0].primitive.shape, PrimitiveShape::None );
	EXPECT_TRUE( source.meshStates[1].bHidden );
	EXPECT_EQ( source.JoinMeshes( 0, {} ), ModelSource::kNoIndex );
	EXPECT_EQ( source.meshStates.size(), 2u );
}

TEST( EditableModelSourceTests, TheBodiesFollowTheirBonesWhenTheyAreSorted )
{
	EditableModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", source ) );
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.collider", source.collider ) );
	source.collider.bodies.emplace_back();
	const auto expectSameNames = [&source]() {
		for( const ColliderBody& body : source.collider.bodies )
		{
			EXPECT_EQ( body.bone < source.GetBoneCount() ? source.skeleton.bones[body.bone].name : "", body.Editor_boneLabel );
		}
	};
	expectSameNames();

	// Note: The right arm goes under the left foot, and a new bone under the left thigh
	const Matrix44 hand = source.GetBoneMatrix( source.FindBone( "Hand.R" ) );
	ASSERT_TRUE( ModelOperations::SetBoneParent( source, source.FindBone( "UpperArm.R" ), source.FindBone( "Foot.L" ) ) );
	const u32              added    = ModelOperations::AddBone( source, source.FindBone( "Thigh.L" ), Matrix44() );
	const std::string      name     = source.skeleton.bones[added].name;
	const std::vector<u32> newIndex = source.SortBones();
	expectSameNames();
	EXPECT_EQ( source.skeleton.bones[newIndex[added]].name, name );
	EXPECT_LT( source.FindBone( "Foot.L" ), source.FindBone( "Hand.R" ) );
	EXPECT_LT( source.FindBone( "Hand.R" ), source.skeleton.bones[source.FindBone( "Foot.L" )].end );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( source.FindBone( "Hand.R" ) ), hand, 1e-4f ) );
	EXPECT_EQ( source.collider.bodies.back().bone, ColliderBody::kNoBone );
}
