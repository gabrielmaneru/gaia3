#include "jointTests.h"
#include "testHumanoid.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>

namespace
{
BoundingBox GetPointsBounds( const std::vector<Vec3>& points )
{
	BoundingBox bounds;
	for( const Vec3& point : points )
	{
		bounds.Add( point );
	}
	return bounds;
}
} // namespace

// The humanoid of the engine, which is the only asset with a skeleton and the bodies and joints of a ragdoll
class HumanoidTests : public JointTests
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", m_Source ) );
		ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "colliders/humanoid.collider", m_Data ) );
	}

	// Note: The bodies have the pose of the model
	void AddRagdoll( const RigidTransform& place )
	{
		constexpr float kLiters = 1000.0f;

		const u64 firstObject = m_Objects.size();
		for( const ColliderBody& body : m_Data.bodies )
		{
			unique<CompoundCollider> compound = new_unique<CompoundCollider>();
			for( const ColliderShape& shape : body.shapes )
			{
				RigidTransform   pose;
				unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
				compound->AddShape( std::move( collider ), pose, shape.density );
			}
			const float mass = compound->GetMassProperties().volume * kLiters;
			AddObject( std::move( compound ), place, mass );
		}
		for( const ColliderJoint& joint : m_Data.joints )
		{
			// Note: The joints are made in the pose of the model
			AddJoint( MakeJoint( joint, m_Objects[firstObject + joint.first], 0, m_Objects[firstObject + joint.second], 0, RigidTransform() ) );
		}
	}

	// Note: How far the joint is out of its limits, in radians. 0 when it is inside
	static float GetPastLimit( const Joint& joint )
	{
		if( const BallJoint* ball = dynamic_cast<const BallJoint*>( &joint ) )
		{
			const float twist = Max( ball->GetLowestTwist() - ball->GetTwist(), ball->GetTwist() - ball->GetHighestTwist() );
			return Max( 0.0f, Max( ball->GetLean() - ball->GetCone(), twist ) );
		}
		const HingeJoint& hinge = dynamic_cast<const HingeJoint&>( joint );
		return Max( 0.0f, Max( hinge.GetLowestAngle() - hinge.GetAngle(), hinge.GetAngle() - hinge.GetHighestAngle() ) );
	}

	ModelSource  m_Source;
	ColliderData m_Data;
};

TEST_F( HumanoidTests, EachBodyMovesTheBoneOfItsLabel )
{
	EXPECT_EQ( m_Data.bodies.size(), 15u );
	EXPECT_EQ( m_Data.joints.size(), 14u );
	for( const ColliderBody& body : m_Data.bodies )
	{
		ASSERT_LT( body.bone, m_Source.GetBoneCount() );
		EXPECT_EQ( m_Source.skeleton.bones[body.bone].name, body.Editor_boneLabel );
		EXPECT_TRUE( m_Source.bones[body.bone].bJoint );
	}

	// Note: Each joint is at the bone of its second body, and joins it to the body of a bone above
	for( const ColliderJoint& joint : m_Data.joints )
	{
		const u32 bone = m_Data.bodies[joint.second].bone;
		EXPECT_EQ( m_Source.skeleton.bones[bone].parent, m_Data.bodies[joint.first].bone );
		EXPECT_TRUE( IsClose( joint.place.position, Vec3( m_Source.GetBoneMatrix( bone ).col[3] ), 1e-4f ) );
	}
}

TEST_F( HumanoidTests, LooksToTheFront )
{
	// Note: The toes are in front of the ankle, and the right hand is on the right
	for( const ColliderBody& body : m_Data.bodies )
	{
		const Vec3 bone( m_Source.GetBoneMatrix( body.bone ).col[3] );
		if( body.Editor_label == "Foot.L" || body.Editor_label == "Foot.R" )
		{
			EXPECT_GT( ( body.shapes[0].pose.position - bone ).Dot( Vec3::V_Front ), 0.0f );
		}
		if( body.Editor_label == "Hand.R" )
		{
			EXPECT_GT( bone.Dot( Vec3::V_Right ), 0.0f );
		}
	}
}

TEST_F( HumanoidTests, ItsShapesAreAroundTheModel )
{
	constexpr float kReach = 0.05f;

	// Note: Without the balls of the joints, which go into the next body. The toes have no body, so they count as part of the foot
	const PolygonMesh&       mesh = m_Source.meshes[0].geometry;
	std::vector<BoundingBox> modelBounds( m_Source.GetBoneCount() );
	for( const Polygon& polygon : mesh.polygons )
	{
		if( polygon.materialSlot == "Joints" )
			continue;

		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32       position = mesh.vertices[polygon.firstVertex + i].position;
			const u32       bone     = GetFirstBone( m_Source.meshes[0], position );
			const BoneData& data     = m_Source.skeleton.bones[bone];
			modelBounds[data.name.starts_with( "Toes" ) ? data.parent : bone].Add( mesh.positions[position] );
		}
	}

	for( const ColliderBody& body : m_Data.bodies )
	{
		RigidTransform         pose;
		const unique<Collider> collider = MakeCollider( body.shapes[0], Vec3::V_One, pose );
		const BoundingBox      bounds   = collider->GetBounds().Transformed( pose );
		EXPECT_TRUE( IsClose( modelBounds[body.bone].min, bounds.min, kReach ) ) << body.Editor_label;
		EXPECT_TRUE( IsClose( modelBounds[body.bone].max, bounds.max, kReach ) ) << body.Editor_label;
	}
}

TEST_F( HumanoidTests, ItsLimbsTurnAroundTheirBalls )
{
	constexpr float kTolerance = 0.005f;

	// Note: The ball of each joint belongs to the bone above. The hips are left out, as the pelvis also has the ball of the waist
	const PolygonMesh& mesh = m_Source.meshes[0].geometry;
	for( const char* name : { "UpperArm.R", "Forearm.R", "Hand.R", "Shin.R", "Foot.R" } )
	{
		const u32   bone = m_Source.FindBone( name );
		BoundingBox ball;
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.vertexCount; ++i )
			{
				const u32 position = mesh.vertices[polygon.firstVertex + i].position;
				if( polygon.materialSlot == "Joints" && GetFirstBone( m_Source.meshes[0], position ) == m_Source.skeleton.bones[bone].parent && mesh.positions[position].x > 0.0f )
				{
					ball.Add( mesh.positions[position] );
				}
			}
		}
		EXPECT_TRUE( IsClose( ball.GetCenter(), Vec3( m_Source.GetBoneMatrix( bone ).col[3] ), kTolerance ) ) << name;
	}
}

TEST_F( HumanoidTests, BothSidesAreTheSame )
{
	for( const char* name : { "UpperArm", "Forearm", "Hand", "Thigh", "Shin", "Foot", "Toes" } )
	{
		const u32 left  = m_Source.FindBone( std::string( name ) + ".L" );
		const u32 right = m_Source.FindBone( std::string( name ) + ".R" );
		ASSERT_NE( left, ModelSource::kNoIndex ) << name;
		ASSERT_NE( right, ModelSource::kNoIndex ) << name;
		const Vec3 place( m_Source.GetBoneMatrix( left ).col[3] );
		EXPECT_TRUE( IsClose( Vec3( m_Source.GetBoneMatrix( right ).col[3] ), Vec3( -place.x, place.y, place.z ), 1e-4f ) ) << name;
	}

	const BoundingBox bounds = GetPointsBounds( m_Source.meshes[0].geometry.positions );
	EXPECT_NEAR( bounds.min.x, -bounds.max.x, 1e-4f );
}

TEST_F( HumanoidTests, StandsOnTheGroundWithItsToesInFrontOfItsFeet )
{
	const BoundingBox bounds = GetPointsBounds( m_Source.meshes[0].geometry.positions );
	EXPECT_NEAR( bounds.min.y, 0.0f, 1e-3f );
	EXPECT_NEAR( bounds.max.y, 1.8f, 1e-3f );
	for( const char* side : { ".L", ".R" } )
	{
		const u32 foot = m_Source.FindBone( std::string( "Foot" ) + side );
		const u32 toes = m_Source.FindBone( std::string( "Toes" ) + side );
		ASSERT_NE( toes, ModelSource::kNoIndex );
		EXPECT_EQ( m_Source.skeleton.bones[toes].parent, foot );
		EXPECT_GT( m_Source.skeleton.bones[toes].defaultTransform.position.Dot( Vec3::V_Front ), 0.05f );
	}
}

TEST_F( HumanoidTests, EachPointFollowsOneBoneAndHasAPlaceInTheTexture )
{
	const PolygonMesh& mesh = m_Source.meshes[0].geometry;
	ASSERT_EQ( mesh.weights.size(), mesh.positions.size() );
	for( const std::vector<VertexWeight>& weights : mesh.weights )
	{
		ASSERT_EQ( weights.size(), 1u );
		EXPECT_FLOAT_EQ( weights[0].weight, 1.0f );
	}
	ASSERT_FALSE( mesh.uvs.empty() );
	for( const Vec2& uv : mesh.uvs )
	{
		EXPECT_TRUE( uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f );
	}

	// Note: The labs color its materials by their names
	EXPECT_EQ( mesh.GetMaterialSlots(), ( std::vector<std::string>{ "Body", "Joints", "Limbs" } ) );
}

TEST_F( HumanoidTests, StandsInsideItsLimits )
{
	AddRagdoll( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 20.0f, 70.0f, 10.0f ) ) ) );
	for( const Joint* joint : m_World.GetJoints() )
	{
		EXPECT_LT( GetStretch( *joint ), 1e-4f );
		EXPECT_LT( GetPastLimit( *joint ), 1e-3f );
	}
}

TEST_F( HumanoidTests, FallsAndComesToRest )
{
	constexpr float kHeight  = 2.0f;
	constexpr float kAtRest  = 0.05f;
	constexpr float kStretch = 0.005f;

	AddObject( new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Static );
	AddRagdoll( RigidTransform( Vec3( 0.0f, kHeight, 0.0f ), GetQuatFromEuler( Vec3( 50.0f, 0.0f, 20.0f ) ) ) );
	RunSeconds( 10.0f );
	for( const PhysicsActor* object : m_Objects )
	{
		EXPECT_LT( object->GetBodyLinearVelocity( 0 ).Length(), kAtRest );
		if( object->GetBodyType() == BodyType::Dynamic )
		{
			EXPECT_GT( object->GetBodyCentroid( 0 ).y, 0.0f );
			EXPECT_LT( object->GetBodyCentroid( 0 ).y, 1.0f );
		}
	}
	for( const Joint* joint : m_World.GetJoints() )
	{
		EXPECT_LT( GetStretch( *joint ), kStretch );
		EXPECT_LT( GetPastLimit( *joint ), ToRadians( 5.0f ) );
	}
}
