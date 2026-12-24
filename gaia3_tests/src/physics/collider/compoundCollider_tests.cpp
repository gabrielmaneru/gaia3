#include "../testActors.h"
#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/sphereCollider.h>

#include <cfloat>
#include <utility>

namespace
{
const RigidTransform kPose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );

Vec3 MakeDirection( int i )
{
	return GetQuatFromEuler( Vec3( static_cast<float>( i ) * 37.0f, static_cast<float>( i ) * 53.0f, 0.0f ) ).Rotate( Vec3::V_Right );
}

RigidTransform MakePlace( const Vec3& position )
{
	return RigidTransform( position, Quat::V_Identity );
}

// Note: A box cut in two across Z, with one half turned on its side. Together they fill the same space as the box
void AddHalves( CompoundCollider& compound, const Vec3& halfSize )
{
	const float half = halfSize.z * 0.5f;
	compound.AddShape( new_unique<BoxCollider>( Vec3( halfSize.x, halfSize.y, half ) ), MakePlace( Vec3( 0.0f, 0.0f, half ) ) );
	compound.AddShape( new_unique<BoxCollider>( Vec3( halfSize.y, halfSize.x, half ) ), RigidTransform( Vec3( 0.0f, 0.0f, -half ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
}

SupportPointInfo GetSupport( const Collider& collider, const RigidTransform& pose, const Vec3& direction )
{
	SupportPointInfo support;
	GetTransformedSupportPoint( collider, pose, direction, support );
	return support;
}

// Note: The inertia around a direction, for any axes of the mass properties
float GetInertiaAround( const MassProperties& mass, const Vec3& direction )
{
	const Vec3 local = mass.axes.Inverse().Rotate( direction );
	return Dot( local * local, mass.inertia );
}

void ExpectSameMass( const MassProperties& mass, const MassProperties& expected )
{
	EXPECT_NEAR( mass.volume, expected.volume, 1e-4f );
	EXPECT_TRUE( IsClose( mass.centroid, expected.centroid, 1e-4f ) );
	for( int i = 0; i < 20; ++i )
	{
		EXPECT_NEAR( GetInertiaAround( mass, MakeDirection( i ) ), GetInertiaAround( expected, MakeDirection( i ) ), 1e-3f ) << i;
	}
}

void ExpectSameShape( const Collider& collider, const RigidTransform& pose, const Collider& expected, const RigidTransform& expectedPose )
{
	EXPECT_TRUE( IsClose( TransformPoint( pose, collider.GetCentroid() ), TransformPoint( expectedPose, expected.GetCentroid() ), 1e-4f ) );

	const Vec3 center   = expected.GetBounds().Transformed( expectedPose ).GetCenter();
	int        hitCount = 0;
	for( int i = 0; i < 200; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3 direction = MakeDirection( i );
		const Vec3 farthest  = GetSupport( expected, expectedPose, direction ).point + direction * Scalar( expected.GetRadius() );
		EXPECT_NEAR( GetSupport( collider, pose, direction ).point.Dot( direction ), farthest.Dot( direction ), 1e-4f );

		const Ray  ray( center + direction * Scalar( 5.0f ), Normalize( MakeDirection( i * 7 ) - direction * Scalar( 4.0f ) ) );
		RayHit     hit;
		RayHit     expectedHit;
		const bool bHit = RaycastTransformed( expected, expectedPose, ray, 20.0f, expectedHit );
		ASSERT_EQ( RaycastTransformed( collider, pose, ray, 20.0f, hit ), bHit );
		if( bHit )
		{
			++hitCount;
			EXPECT_NEAR( hit.distance, expectedHit.distance, 1e-3f );
			EXPECT_TRUE( IsClose( hit.point, expectedHit.point, 1e-3f ) );

			// Note: The rounding changes the normal the most when the ray hits the side of a capsule
			EXPECT_TRUE( IsClose( hit.normal, expectedHit.normal, 1e-2f ) );
		}
	}
	EXPECT_GT( hitCount, 20 );
}
} // namespace

TEST( CompoundColliderTests, TwoHalvesOfABoxAreTheWholeOne )
{
	const Vec3       halfSize( 0.5f, 1.0f, 1.6f );
	BoxCollider      whole( halfSize );
	CompoundCollider halves;
	AddHalves( halves, halfSize );
	ExpectSameMass( halves.GetMassProperties(), whole.GetMassProperties() );
	EXPECT_TRUE( IsClose( halves.GetBounds().min, -halfSize, 1e-5f ) );
	EXPECT_TRUE( IsClose( halves.GetBounds().max, halfSize, 1e-5f ) );

	for( const RigidTransform& pose : { kPose, RigidTransform( Vec3( -4.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 20.0f, 60.0f ) ) ) } )
	{
		ExpectSameShape( halves, pose, whole, pose );
	}
}

TEST( CompoundColliderTests, OfOneShapeIsThatShapeInItsPlace )
{
	const RigidTransform place( Vec3( 0.5f, 0.2f, -0.3f ), GetQuatFromEuler( Vec3( 10.0f, 50.0f, 30.0f ) ) );
	auto                 testFn = [&]( auto collider ) {
		SCOPED_TRACE( static_cast<int>( collider.GetType() ) );
		CompoundCollider compound;
		compound.AddShape( new_unique<decltype( collider )>( collider ), place );
		EXPECT_EQ( compound.GetShapePose( 0 ), place );
		ExpectSameShape( compound, kPose, collider, kPose * place );
		EXPECT_EQ( compound.GetBounds().min, collider.GetBounds().Transformed( place ).min );
		EXPECT_EQ( compound.GetBounds().max, collider.GetBounds().Transformed( place ).max );

		const MassProperties mass     = compound.GetMassProperties();
		const MassProperties expected = collider.GetMassProperties();
		EXPECT_EQ( mass.volume, expected.volume );
		EXPECT_EQ( mass.centroid, place.position );
		EXPECT_EQ( mass.inertia, expected.inertia );
		EXPECT_EQ( mass.axes, place.rotation * expected.axes );
	};
	testFn( SphereCollider( 0.8f ) );
	testFn( BoxCollider( Vec3( 0.5f, 1.0f, 0.7f ) ) );
	testFn( CapsuleCollider( 0.5f, 0.8f ) );
	testFn( CylinderCollider( 0.6f, 0.9f ) );
}

// Note: Two balls joined by a stick. Each ball alone would have an inertia of m ( r^2 * 2/5 + d^2 ) across the stick
TEST( CompoundColliderTests, ADumbbellIsHarderToTurnAcrossThanAlong )
{
	constexpr float kRadius   = 0.5f;
	constexpr float kDistance = 2.0f;

	CompoundCollider dumbbell;
	dumbbell.AddShape( new_unique<SphereCollider>( kRadius ), MakePlace( Vec3( -kDistance, 0.0f, 0.0f ) ) );
	dumbbell.AddShape( new_unique<SphereCollider>( kRadius ), MakePlace( Vec3( kDistance, 0.0f, 0.0f ) ) );
	const MassProperties mass = dumbbell.GetMassProperties();
	const float          own  = 0.4f * kRadius * kRadius;
	EXPECT_TRUE( IsClose( mass.centroid, Vec3::V_Zero, 1e-5f ) );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Right ), own, 1e-4f );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Up ), own + kDistance * kDistance, 1e-3f );
}

// Note: The ray goes between the legs of a U, which is inside the hull around it
TEST( CompoundColliderTests, NothingIsInItsGap )
{
	CompoundCollider compound;
	compound.AddShape( new_unique<BoxCollider>( Vec3( 1.5f, 0.25f, 0.5f ) ) );
	compound.AddShape( new_unique<BoxCollider>( Vec3( 0.25f, 1.0f, 0.5f ) ), MakePlace( Vec3( -1.25f, 1.25f, 0.0f ) ) );
	compound.AddShape( new_unique<BoxCollider>( Vec3( 0.25f, 1.0f, 0.5f ) ), MakePlace( Vec3( 1.25f, 1.25f, 0.0f ) ) );

	RayHit hit;
	EXPECT_FALSE( compound.Raycast( Ray( Vec3( 0.0f, 1.0f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) ), 10.0f, hit ) );
	ASSERT_TRUE( compound.Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	EXPECT_NEAR( hit.distance, 4.75f, 1e-4f );
	EXPECT_FALSE( compound.Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), 4.0f, hit ) );
}

TEST( CompoundColliderTests, SomeOfItsShapesHaveTheMassOfThoseAlone )
{
	CompoundCollider all;
	CompoundCollider some;
	for( u32 i = 0; i < 4; ++i )
	{
		const Vec3           size( 0.5f + 0.1f * static_cast<float>( i ), 0.5f, 0.3f );
		const RigidTransform pose    = MakePlace( Vec3( static_cast<float>( i ), 1.0f, 0.0f ) );
		const float          density = 1.0f + static_cast<float>( i );
		all.AddShape( new_unique<BoxCollider>( size ), pose, density );
		if( i % 2 == 1 )
		{
			some.AddShape( new_unique<BoxCollider>( size ), pose, density );
		}
	}
	const MassProperties found    = all.GetMassProperties( { 1, 3 } );
	const MassProperties expected = some.GetMassProperties();
	EXPECT_EQ( found.volume, expected.volume );
	EXPECT_EQ( found.centroid, expected.centroid );
	EXPECT_EQ( found.inertia, expected.inertia );
	EXPECT_LT( found.volume, all.GetMassProperties().volume );
}

TEST( CompoundColliderTests, MovingOrRemovingAShapeLeavesTheBodyInItsPlace )
{
	PhysicsWorld     world;
	PhysicsActor&    actor = *world.CreateActor();
	CompoundCollider compound;
	const Collider&  first  = compound.AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	const Collider&  second = compound.AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), MakePlace( Vec3( 2.0f, 0.0f, 0.0f ) ) );
	SetMassProperties( actor, 1.0f, compound.GetMassProperties() );
	actor.SetInterpolatedPose( kPose );
	EXPECT_TRUE( IsClose( actor.GetCentroid(), TransformPoint( kPose, Vec3( 1.0f, 0.0f, 0.0f ) ), 1e-5f ) );

	compound.SetShapePose( 1, MakePlace( Vec3( 0.0f, 4.0f, 0.0f ) ) );
	SetMassProperties( actor, 1.0f, compound.GetMassProperties() );
	EXPECT_TRUE( IsClose( actor.GetCentroid(), TransformPoint( kPose, Vec3( 0.0f, 2.0f, 0.0f ) ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( kPose, compound.GetCentroid() ), actor.GetCentroid(), 1e-5f ) );

	const unique<Collider> removed = compound.RemoveShape( 0 );
	SetMassProperties( actor, 1.0f, compound.GetMassProperties() );
	EXPECT_EQ( removed.get(), &first );
	ASSERT_EQ( compound.GetShapeCount(), 1u );
	EXPECT_EQ( &compound.GetShape( 0 ), &second );
	EXPECT_TRUE( IsClose( actor.GetCentroid(), TransformPoint( kPose, Vec3( 0.0f, 4.0f, 0.0f ) ), 1e-5f ) );
	EXPECT_EQ( actor.GetBodyPose( 0 ), kPose );
	EXPECT_EQ( actor.GetLinearVelocity(), Vec3::V_Zero );
}

TEST( CompoundColliderTests, ItsShapesAreWhereItsPoseSays )
{
	CompoundCollider compound;
	compound.AddShape( new_unique<SphereCollider>( 0.5f ), RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ) ) );
	compound.AddShape( new_unique<BoxCollider>(), MakePlace( Vec3( -1.0f, 0.0f, 2.0f ) ) );
	for( u32 i = 0; i < compound.GetShapeCount(); ++i )
	{
		EXPECT_EQ( compound.FindShapePose( kPose, i ), kPose * compound.GetShapePose( i ) );
	}

	// Note: A simple collider is its only shape, with the same pose
	EXPECT_EQ( SphereCollider().FindShapePose( kPose, 0 ), kPose );
}

TEST( CompoundColliderTests, ItsFlagsAreAllOfItsShapes )
{
	constexpr u32 kWorld  = 1u << 1;
	constexpr u32 kBullet = 1u << 2;
	constexpr u32 kPlayer = 1u << 3;

	auto makeFlagsFn = []( u32 types, u32 resolve, u32 detect ) {
		CollisionFlags flags;
		flags.types   = types;
		flags.resolve = resolve;
		flags.detect  = detect;
		return flags;
	};
	auto expectFlagsFn = []( const Collider& collider, const CollisionFlags& expected ) {
		EXPECT_EQ( collider.GetCollisionFlags().types, expected.types );
		EXPECT_EQ( collider.GetCollisionFlags().resolve, expected.resolve );
		EXPECT_EQ( collider.GetCollisionFlags().detect, expected.detect );
	};

	CompoundCollider compound;
	unique<Collider> simple = new_unique<BoxCollider>();
	simple->SetCollisionFlags( makeFlagsFn( kWorld, kWorld, kPlayer ) );
	compound.AddShape( std::move( simple ) );
	compound.AddShape( new_unique<SphereCollider>() );
	expectFlagsFn( compound, makeFlagsFn( kWorld | 1u, CollisionFlags::kAll, 0 ) );

	// Note: One shape detects the player and the other pushes it, so the whole compound pushes it
	compound.SetShapeFlags( 1, makeFlagsFn( kBullet, kBullet | kPlayer, 0 ) );
	expectFlagsFn( compound, makeFlagsFn( kWorld | kBullet, kWorld | kBullet | kPlayer, 0 ) );
	expectFlagsFn( compound.GetShape( 0 ), makeFlagsFn( kWorld, kWorld, kPlayer ) );

	// Note: The flags of the compound never skip something that one of its shapes would detect or push
	for( u32 bits = 0; bits < 512; ++bits )
	{
		const CollisionFlags other = makeFlagsFn( bits & 7u, bits >> 3 & 7u, bits >> 6 & 7u & ~( bits >> 3 ) );
		compound.SetShapeFlags( 0, makeFlagsFn( bits * 5 & 7u, bits * 11 >> 2 & 7u, bits * 3 >> 1 & 7u & ~( bits * 11 >> 2 ) ) );
		compound.SetShapeFlags( 1, makeFlagsFn( bits * 7 >> 3 & 7u, bits * 13 >> 4 & 7u, bits * 17 >> 5 & 7u & ~( bits * 13 >> 4 ) ) );
		for( u32 shape = 0; shape < 2; ++shape )
		{
			EXPECT_GE( compound.GetCollisionFlags().GetResponse( other ), compound.GetShape( shape ).GetCollisionFlags().GetResponse( other ) ) << bits;
		}
	}

	compound.SetCollisionFlags( makeFlagsFn( kPlayer, kWorld, kBullet ) );
	for( u32 shape = 0; shape < 2; ++shape )
	{
		expectFlagsFn( compound.GetShape( shape ), makeFlagsFn( kPlayer, kWorld, kBullet ) );
	}
	compound.SetShapeFlags( 0, makeFlagsFn( kWorld, kWorld, 0 ) );
	compound.RemoveShape( 0 );
	expectFlagsFn( compound, makeFlagsFn( kPlayer, kWorld, kBullet ) );
}

TEST( CompoundColliderTests, AShapeWeighsWhatItsDensitySays )
{
	const Vec3       halfSize( 0.5f, 0.5f, 0.5f );
	CompoundCollider hammer;
	hammer.AddShape( new_unique<BoxCollider>( halfSize ) );
	hammer.AddShape( new_unique<BoxCollider>( halfSize ), MakePlace( Vec3( 4.0f, 0.0f, 0.0f ) ), 3.0f );
	EXPECT_TRUE( IsClose( hammer.GetMassProperties().centroid, Vec3( 3.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: The mass properties are the ones without that shape, which can still be touched
	const MassProperties mass = hammer.GetMassProperties();
	hammer.AddShape( new_unique<SphereCollider>( 2.0f ), MakePlace( Vec3( 0.0f, 5.0f, 0.0f ) ), 0.0f );
	ExpectSameMass( hammer.GetMassProperties(), mass );
	EXPECT_NEAR( hammer.GetBounds().max.y, 7.0f, 1e-5f );

	CompoundCollider weightless;
	weightless.AddShape( new_unique<BoxCollider>( halfSize ), MakePlace( Vec3( 1.0f, 0.0f, 0.0f ) ), 0.0f );
	EXPECT_GT( weightless.GetMassProperties().inertia.x, 0.0f );
	EXPECT_EQ( weightless.GetMassProperties().centroid, Vec3::V_Zero );
}

TEST( CompoundColliderTests, WithoutShapesItIsOnlyAPlace )
{
	CompoundCollider compound;
	for( int i = 0; i < 2; ++i )
	{
		EXPECT_TRUE( compound.IsEmpty() );
		EXPECT_EQ( GetSupport( compound, kPose, Vec3::V_Up ).point, kPose.position );
		EXPECT_EQ( compound.GetBounds().Transformed( kPose ).min, kPose.position );
		EXPECT_EQ( compound.GetBounds().Transformed( kPose ).max, kPose.position );
		EXPECT_EQ( TransformPoint( kPose, compound.GetCentroid() ), kPose.position );
		EXPECT_GT( compound.GetMassProperties().inertia.x, 0.0f );

		RayHit hit;
		EXPECT_FALSE( RaycastTransformed( compound, kPose, Ray( kPose.position + Vec3::V_Up, Vec3::V_Down ), 10.0f, hit ) );

		// Note: A hull without its file doesn't count either
		compound.AddShape( new_unique<HullCollider>(), MakePlace( Vec3( 5.0f, 0.0f, 0.0f ) ) );
	}

	compound.AddShape( new_unique<SphereCollider>( 1.0f ) );
	EXPECT_FALSE( compound.IsEmpty() );
	EXPECT_TRUE( IsClose( TransformPoint( kPose, compound.GetCentroid() ), kPose.position, 1e-5f ) );
	EXPECT_TRUE( IsClose( compound.GetBounds().GetSize(), Vec3( 2.0f, 2.0f, 2.0f ), 1e-5f ) );
}
