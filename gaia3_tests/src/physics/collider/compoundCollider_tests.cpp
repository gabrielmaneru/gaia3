#include "testHelpers.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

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

// Note: A box cut across Z, with one of the halves lying on its side, which fills the same place
void AddHalves( CompoundCollider& compound, const Vec3& halfSize )
{
	const float half = halfSize.z * 0.5f;
	compound.AddShape( new_unique<BoxCollider>( Vec3( halfSize.x, halfSize.y, half ) ), MakePlace( Vec3( 0.0f, 0.0f, half ) ) );
	compound.AddShape( new_unique<BoxCollider>( Vec3( halfSize.y, halfSize.x, half ) ), RigidTransform( Vec3( 0.0f, 0.0f, -half ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
}

SupportPointInfo GetSupport( const Collider& collider, const Vec3& direction )
{
	SupportPointInfo support;
	collider.GetSupportPoint( direction, support );
	return support;
}

// Note: How hard it is to turn around a direction, whatever its axes are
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

void ExpectSameShape( const Collider& collider, const Collider& expected )
{
	EXPECT_TRUE( IsClose( collider.GetCentroid(), expected.GetCentroid(), 1e-4f ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().min, expected.GetBounds().min, 1e-4f ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().max, expected.GetBounds().max, 1e-4f ) );

	const Vec3 center   = expected.GetBounds().GetCenter();
	int        hitCount = 0;
	for( int i = 0; i < 200; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3 direction = MakeDirection( i );
		const Vec3 farthest  = GetSupport( expected, direction ).point + direction * Scalar( expected.GetRadius() );
		EXPECT_NEAR( GetSupport( collider, direction ).point.Dot( direction ), farthest.Dot( direction ), 1e-4f );

		const Ray  ray( center + direction * Scalar( 5.0f ), Normalize( MakeDirection( i * 7 ) - direction * Scalar( 4.0f ) ) );
		RayHit     hit;
		RayHit     expectedHit;
		const bool bHit = expected.Raycast( ray, 20.0f, expectedHit );
		ASSERT_EQ( collider.Raycast( ray, 20.0f, hit ), bHit );
		if( bHit )
		{
			++hitCount;
			EXPECT_NEAR( hit.distance, expectedHit.distance, 1e-3f );
			EXPECT_TRUE( IsClose( hit.point, expectedHit.point, 1e-3f ) );
			EXPECT_TRUE( IsClose( hit.normal, expectedHit.normal, 1e-3f ) );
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

	whole.SetPose( kPose );
	halves.SetPose( kPose );
	halves.PlaceShapes();
	ExpectSameShape( halves, whole );

	RigidBody body;
	body.Place( RigidTransform( Vec3( -4.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 20.0f, 60.0f ) ) ) );
	whole.SetBody( &body );
	halves.SetBody( &body );
	halves.PlaceShapes();
	ExpectSameShape( halves, whole );
}

TEST( CompoundColliderTests, OfOneShapeIsThatShapeInItsPlace )
{
	const RigidTransform place( Vec3( 0.5f, 0.2f, -0.3f ), GetQuatFromEuler( Vec3( 10.0f, 50.0f, 30.0f ) ) );
	auto                 testFn = [&]( auto collider ) {
		SCOPED_TRACE( static_cast<int>( collider.GetType() ) );
		CompoundCollider compound;
		compound.SetPose( kPose );
		compound.AddShape( new_unique<decltype( collider )>( collider ), place );
		collider.SetPose( kPose * place );
		EXPECT_EQ( compound.GetShape( 0 ).GetPose(), collider.GetPose() );
		EXPECT_EQ( compound.GetShapePose( 0 ), place );
		ExpectSameShape( compound, collider );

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

// Note: Two balls on a stick, which the spheres alone would turn around its middle by r^2 * 2/5 + d^2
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

// Note: The ray goes between the legs of a U, where the hull around it is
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

TEST( CompoundColliderTests, MovingOrRemovingAShapeLeavesTheBodyInItsPlace )
{
	RigidBody        body;
	CompoundCollider compound;
	compound.SetBody( &body );
	const Collider& first  = compound.AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	const Collider& second = compound.AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), MakePlace( Vec3( 2.0f, 0.0f, 0.0f ) ) );
	body.SetMassProperties( 1.0f, compound.GetMassProperties() );
	body.Place( kPose );
	EXPECT_TRUE( IsClose( body.GetCentroid(), TransformPoint( kPose, Vec3( 1.0f, 0.0f, 0.0f ) ), 1e-5f ) );

	compound.SetShapePose( 1, MakePlace( Vec3( 0.0f, 4.0f, 0.0f ) ) );
	body.SetMassProperties( 1.0f, compound.GetMassProperties() );
	EXPECT_TRUE( IsClose( body.GetCentroid(), TransformPoint( kPose, Vec3( 0.0f, 2.0f, 0.0f ) ), 1e-5f ) );
	EXPECT_TRUE( IsClose( compound.GetCentroid(), body.GetCentroid(), 1e-5f ) );
	EXPECT_TRUE( IsClose( second.GetPose().position, TransformPoint( kPose, Vec3( 0.0f, 4.0f, 0.0f ) ), 1e-5f ) );
	EXPECT_EQ( first.GetPose(), kPose );

	const unique<Collider> removed = compound.RemoveShape( 0 );
	body.SetMassProperties( 1.0f, compound.GetMassProperties() );
	EXPECT_EQ( removed.get(), &first );
	ASSERT_EQ( compound.GetShapeCount(), 1u );
	EXPECT_EQ( &compound.GetShape( 0 ), &second );
	EXPECT_TRUE( IsClose( body.GetCentroid(), TransformPoint( kPose, Vec3( 0.0f, 4.0f, 0.0f ) ), 1e-5f ) );
	EXPECT_EQ( body.GetPose(), kPose );
	EXPECT_EQ( body.GetLinearVelocity(), Vec3::V_Zero );
}

// Note: Its body only moves the compound, and the world its shapes with it
TEST( CompoundColliderTests, ItsShapesFollowItInTheWorld )
{
	RigidBody        body;
	CompoundCollider compound;
	compound.SetBody( &body );
	compound.AddShape( new_unique<SphereCollider>( 0.5f ), RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ) ) );
	compound.AddShape( new_unique<BoxCollider>(), MakePlace( Vec3( -1.0f, 0.0f, 2.0f ) ) );
	body.SetMassProperties( 1.0f, compound.GetMassProperties() );
	body.SetLinearVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	body.SetAngularVelocity( Vec3( 3.0f, 2.0f, 1.0f ) );

	PhysicsWorld world;
	world.AddBody( &body );
	world.AddCollider( &compound );
	for( int i = 0; i < 30; ++i )
	{
		world.Update( world.GetStepTime() );
		for( u32 shape = 0; shape < compound.GetShapeCount(); ++shape )
		{
			EXPECT_EQ( compound.GetShape( shape ).GetPose(), body.GetPose() * compound.GetShapePose( shape ) );
		}
	}
	EXPECT_GT( body.GetPose().position.Distance( Vec3::V_Zero ), 0.5f );

	body.Place( kPose );
	world.UpdateCollider( &compound );
	EXPECT_EQ( compound.GetShape( 0 ).GetPose(), body.GetPose() * compound.GetShapePose( 0 ) );
	world.RemoveCollider( &compound );
	world.RemoveBody( &body );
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

	// Note: The player is detected by one and resolved by the other, so together it is resolved
	compound.SetShapeFlags( 1, makeFlagsFn( kBullet, kBullet | kPlayer, 0 ) );
	expectFlagsFn( compound, makeFlagsFn( kWorld | kBullet, kWorld | kBullet | kPlayer, 0 ) );
	expectFlagsFn( compound.GetShape( 0 ), makeFlagsFn( kWorld, kWorld, kPlayer ) );

	// Note: Skipping a compound never loses what one of its shapes would do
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

	// Note: As if the rest weren't there, though it can still be touched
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
	compound.SetPose( kPose );
	for( int i = 0; i < 2; ++i )
	{
		EXPECT_TRUE( compound.IsEmpty() );
		EXPECT_EQ( GetSupport( compound, Vec3::V_Up ).point, kPose.position );
		EXPECT_EQ( compound.GetBounds().min, kPose.position );
		EXPECT_EQ( compound.GetBounds().max, kPose.position );
		EXPECT_EQ( compound.GetCentroid(), kPose.position );
		EXPECT_GT( compound.GetMassProperties().inertia.x, 0.0f );

		RayHit hit;
		EXPECT_FALSE( compound.Raycast( Ray( kPose.position + Vec3::V_Up, Vec3::V_Down ), 10.0f, hit ) );

		// Note: One without its file doesn't count either
		compound.AddShape( new_unique<HullCollider>(), MakePlace( Vec3( 5.0f, 0.0f, 0.0f ) ) );
	}

	compound.AddShape( new_unique<SphereCollider>( 1.0f ) );
	EXPECT_FALSE( compound.IsEmpty() );
	EXPECT_TRUE( IsClose( compound.GetCentroid(), kPose.position, 1e-5f ) );
	EXPECT_TRUE( IsClose( compound.GetBounds().GetSize(), Vec3( 2.0f, 2.0f, 2.0f ), 1e-5f ) );
}
