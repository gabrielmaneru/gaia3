#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/colliderData.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/rigidBody.h>

#include <cfloat>
#include <math.h>
#include <utility>

namespace
{
// Note: The two bodies are at the same place, like in the rest pose
PhysicsActor& AddTwoBodies( PhysicsWorld& world, const RigidTransform& place )
{
	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	compound->AddShape( new_unique<BoxCollider>( Vec3::V_One ) );
	compound->AddShape( new_unique<BoxCollider>( Vec3::V_One ) );

	PhysicsActor& actor = *world.CreateActor();
	actor.SetCollider( std::move( compound ), { 0, 1 } );
	actor.SetInterpolatedPose( place );
	return actor;
}

const ColliderType kSolidTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };

ColliderShape MakeSolid( ColliderType type, const RigidTransform& pose )
{
	ColliderShape shape;
	shape.type   = type;
	shape.pose   = pose;
	shape.size   = Vec3( 1.0f, 2.0f, 3.0f );
	shape.radius = 0.4f;
	shape.height = 2.0f;
	return shape;
}

BoundingBox GetShapeBox( const ColliderShape& shape, const Vec3& scale = Vec3::V_One )
{
	RigidTransform         pose;
	const unique<Collider> collider = MakeCollider( shape, scale, pose );
	return collider->GetBounds().Transformed( pose );
}

void ExpectSameBox( const BoundingBox& box, const Vec3& min, const Vec3& max )
{
	EXPECT_TRUE( IsClose( box.min, min, 1e-3f ) ) << box.min.x << " " << box.min.y << " " << box.min.z;
	EXPECT_TRUE( IsClose( box.max, max, 1e-3f ) ) << box.max.x << " " << box.max.y << " " << box.max.z;
}
} // namespace

TEST( ColliderDataTests, EachSolidHasItsSizesInItsPlace )
{
	const Vec3           center( 5.0f, 6.0f, 7.0f );
	const RigidTransform pose( center, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	const Vec3           halfSizes[] = { Vec3( 0.4f, 0.4f, 0.4f ), Vec3( 1.0f, 0.5f, 1.5f ), Vec3( 1.0f, 0.4f, 0.4f ), Vec3( 1.0f, 0.4f, 0.4f ) };
	for( int i = 0; i < 4; ++i )
	{
		const ColliderShape shape = MakeSolid( kSolidTypes[i], pose );
		ExpectSameBox( GetShapeBox( shape ), center - halfSizes[i], center + halfSizes[i] );

		RigidTransform place;
		EXPECT_EQ( MakeCollider( shape, Vec3::V_One, place )->GetType(), kSolidTypes[i] );
	}
}

TEST( ColliderDataTests, AColliderTakesWhatItsShapeHasOfASize )
{
	const ShapeSize size{ Vec3( 1.0f, 2.0f, 3.0f ), 0.4f, 2.0f };
	const Vec3      scale( 2.0f, 3.0f, 0.5f );
	const Vec3      halfSizes[] = { Vec3( 1.2f, 1.2f, 1.2f ), Vec3( 1.0f, 3.0f, 0.75f ), Vec3( 0.8f, 3.0f, 0.8f ), Vec3( 0.8f, 3.0f, 0.8f ) };
	for( int i = 0; i < 4; ++i )
	{
		const unique<Collider> collider = MakeCollider( kSolidTypes[i] );
		ASSERT_EQ( collider->GetType(), kSolidTypes[i] );
		collider->SetShapeSize( size, scale );
		ExpectSameBox( collider->GetBounds(), -halfSizes[i], halfSizes[i] );

		// Note: A shape without size still has an inertia
		collider->SetShapeSize( size, Vec3::V_Zero );
		EXPECT_GT( collider->GetMassProperties().inertia.x, 0.0f );
	}
}

TEST( ColliderDataTests, ASimpleColliderIsItsOnlyShape )
{
	const unique<Collider> box = MakeCollider( ColliderType::Box );
	ASSERT_EQ( box->GetShapeCount(), 1u );
	EXPECT_EQ( &box->GetShape( 0 ), box.get() );
	EXPECT_EQ( box->GetShapePose( 0 ), RigidTransform::V_Identity );

	CollisionFlags flags;
	flags.types = 4;
	box->SetShapeFlags( 0, flags );
	EXPECT_EQ( box->GetCollisionFlags().types, 4u );
}

TEST( ColliderDataTests, ScalingTheEntityIsTheSameAsScalingTheShape )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	const Vec3           scale( 2.0f, 3.0f, -0.5f );
	for( const ColliderType type : kSolidTypes )
	{
		ColliderShape     shape  = MakeSolid( type, pose );
		const BoundingBox scaled = GetShapeBox( shape, scale );
		shape.Transform( MakeScale( scale ) );
		ExpectSameBox( GetShapeBox( shape ), scaled.min, scaled.max );
		EXPECT_TRUE( IsClose( scaled.GetCenter(), Vec3( 2.0f, 6.0f, -1.5f ), 1e-4f ) );
	}

	// Note: The X of the shape is along the world's Z, so that scale changes its X
	ColliderShape box = MakeSolid( ColliderType::Box, pose );
	box.Transform( MakeScale( scale ) );
	EXPECT_TRUE( IsClose( box.size, Vec3( 0.5f, 6.0f, 6.0f ), 1e-4f ) );
}

TEST( ColliderDataTests, AJointOfEachTypeHasItsValues )
{
	const RigidTransform model( Vec3( 10.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	PhysicsWorld         world;
	PhysicsActor&        actor = AddTwoBodies( world, model );

	ColliderJoint joint;
	joint.place    = RigidTransform( Vec3( 1.0f, 2.0f, 0.0f ), Quat::V_Identity );
	joint.cone     = 0.5f;
	joint.lowest   = -0.2f;
	joint.highest  = 0.3f;
	joint.middle   = GetQuatFromRotationVector( Vec3( 0.4f, 0.0f, 0.0f ) );
	joint.friction = 2.0f;

	const unique<Joint> madeBall = MakeJoint( joint, &actor, 0, &actor, 1, actor.GetLocalPose() );
	const BallJoint*    ball     = dynamic_cast<const BallJoint*>( madeBall.get() );
	ASSERT_NE( ball, nullptr );
	EXPECT_EQ( ball->GetCone(), 0.5f );
	EXPECT_EQ( ball->GetLowestTwist(), -0.2f );
	EXPECT_EQ( ball->GetHighestTwist(), 0.3f );
	EXPECT_EQ( ball->GetFriction(), 2.0f );
	EXPECT_NEAR( ball->GetLean(), 0.4f, 1e-4f );
	EXPECT_TRUE( IsClose( ball->GetFirstWorldFrame().position, TransformPoint( model, joint.place.position ), 1e-5f ) );

	joint.type                    = JointType::Hinge;
	joint.motorSpeed              = 3.0f;
	joint.motorTorque             = 4.0f;
	const unique<Joint> madeHinge = MakeJoint( joint, &actor, 0, &actor, 1, actor.GetLocalPose() );
	const HingeJoint*   hinge     = dynamic_cast<const HingeJoint*>( madeHinge.get() );
	ASSERT_NE( hinge, nullptr );
	EXPECT_EQ( hinge->GetHighestAngle(), 0.3f );
	EXPECT_EQ( hinge->GetMotorSpeed(), 3.0f );
	EXPECT_EQ( hinge->GetMotorTorque(), 4.0f );
	EXPECT_NEAR( hinge->GetAngle(), 0.0f, 1e-4f );

	joint.type                     = JointType::Spring;
	joint.end                      = Vec3( 1.0f, 5.0f, 0.0f );
	joint.length                   = 2.5f;
	joint.frequency                = 3.0f;
	joint.bBodiesCollide           = true;
	const unique<Joint> madeSpring = MakeJoint( joint, &actor, 0, &actor, 1, actor.GetLocalPose() );
	const SpringJoint*  spring     = dynamic_cast<const SpringJoint*>( madeSpring.get() );
	ASSERT_NE( spring, nullptr );
	EXPECT_NEAR( spring->GetDistance(), 3.0f, 1e-4f );
	EXPECT_EQ( spring->GetLength(), 2.5f );
	EXPECT_EQ( spring->GetFrequency(), 3.0f );
	EXPECT_TRUE( spring->DoBodiesCollide() );
}

// Note: The mirrored joint has to give the same angle for the mirror of the same turn
TEST( ColliderDataTests, AMirroredJointBendsTheMirroredWay )
{
	const Quat     turn = GetQuatFromRotationVector( Vec3( 0.2f, 0.3f, -0.1f ) );
	const Vec3     scale( -1.0f, 1.0f, 1.0f );
	const Quat     mirroredTurn( turn.x, -turn.y, -turn.z, turn.w );
	const Matrix44 mirror = MakeScale( scale );
	for( const JointType type : { JointType::Ball, JointType::Hinge } )
	{
		ColliderJoint joint;
		joint.type    = type;
		joint.place   = RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 20.0f, 50.0f, 70.0f ) ) );
		joint.lowest  = -0.5f;
		joint.highest = 1.0f;
		joint.middle  = GetQuatFromEuler( Vec3( 10.0f, 5.0f, 20.0f ) );

		ColliderJoint mirrored = joint;
		mirrored.Editor_Transform( mirror );
		EXPECT_TRUE( IsClose( mirrored.place.position, Vec3( -1.0f, 2.0f, 3.0f ), 1e-5f ) );

		PhysicsWorld        world;
		PhysicsActor&       actor        = AddTwoBodies( world, RigidTransform() );
		const unique<Joint> made         = MakeJoint( joint, &actor, 0, &actor, 1, RigidTransform() );
		const unique<Joint> madeMirrored = MakeJoint( mirrored, &actor, 0, &actor, 1, RigidTransform() );
		actor.SetBodyPose( 1, RigidTransform( Vec3::V_Zero, turn ) );
		const BallJoint*  ball  = dynamic_cast<const BallJoint*>( made.get() );
		const HingeJoint* hinge = dynamic_cast<const HingeJoint*>( made.get() );
		const float       lean  = ball != nullptr ? ball->GetLean() : 0.0f;
		const float       angle = ball != nullptr ? ball->GetTwist() : hinge->GetAngle();

		actor.SetBodyPose( 1, RigidTransform( Vec3::V_Zero, mirroredTurn ) );
		if( ball != nullptr )
		{
			const BallJoint* other = dynamic_cast<const BallJoint*>( madeMirrored.get() );
			EXPECT_NEAR( other->GetLean(), lean, 1e-4f );
			EXPECT_NEAR( other->GetTwist(), -angle, 1e-4f );
			EXPECT_EQ( mirrored.lowest, -1.0f );
			EXPECT_EQ( mirrored.highest, 0.5f );
		}
		else
		{
			EXPECT_NEAR( dynamic_cast<const HingeJoint*>( madeMirrored.get() )->GetAngle(), angle, 1e-4f );
			EXPECT_EQ( mirrored.lowest, -0.5f );
		}
	}
}

TEST( ColliderDataTests, AScaledSpringIsLongerByAsMuch )
{
	ColliderJoint joint;
	joint.type     = JointType::Spring;
	joint.end      = Vec3( 0.0f, 2.0f, 0.0f );
	joint.length   = 2.0f;
	joint.shortest = 1.0f;
	joint.Editor_Transform( MakeScale( Vec3( 3.0f, 3.0f, 3.0f ) ) );
	EXPECT_TRUE( IsClose( joint.end, Vec3( 0.0f, 6.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( joint.length, 6.0f, 1e-4f );
	EXPECT_NEAR( joint.shortest, 3.0f, 1e-4f );
	EXPECT_EQ( joint.longest, FLT_MAX );
}
