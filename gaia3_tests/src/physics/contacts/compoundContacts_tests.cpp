#include "../testActors.h"
#include "testAsserts.h"
#include "testContacts.h"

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
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <cfloat>
#include <functional>
#include <math.h>
#include <random>
#include <set>
#include <utility>
#include <vector>

namespace
{
constexpr u32 kWorldType  = 1u << 1;
constexpr u32 kBulletType = 1u << 2;

RigidTransform MakePlace( const Vec3& position )
{
	return RigidTransform( position, Quat::V_Identity );
}

CollisionFlags MakeFlags( u32 types, u32 resolve, u32 detect = 0 )
{
	CollisionFlags flags;
	flags.types   = types;
	flags.resolve = resolve;
	flags.detect  = detect;
	return flags;
}

// Note: Two boxes next to each other along X, with their top at 0
unique<CompoundCollider> MakeTwoBoxes( const Vec3& halfSize )
{
	const float              half     = halfSize.x * 0.5f;
	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	compound->AddShape( new_unique<BoxCollider>( Vec3( half, halfSize.y, halfSize.z ) ), MakePlace( Vec3( -half, -halfSize.y, 0.0f ) ) );
	compound->AddShape( new_unique<BoxCollider>( Vec3( half, halfSize.y, halfSize.z ) ), MakePlace( Vec3( half, -halfSize.y, 0.0f ) ) );
	return compound;
}

// Note: Goes from its feet up to one unit. Its top is the first shape
unique<CompoundCollider> MakeTable()
{
	unique<CompoundCollider> table = new_unique<CompoundCollider>();
	table->AddShape( new_unique<BoxCollider>( Vec3( 1.0f, 0.1f, 1.0f ) ), MakePlace( Vec3( 0.0f, 0.9f, 0.0f ) ) );
	for( const float x : { -0.9f, 0.9f } )
	{
		for( const float z : { -0.9f, 0.9f } )
		{
			table->AddShape( new_unique<BoxCollider>( Vec3( 0.1f, 0.4f, 0.1f ) ), MakePlace( Vec3( x, 0.4f, z ) ) );
		}
	}
	return table;
}

unique<MeshCollider> MakeMeshFloor( float size )
{
	const std::vector<Vec3> positions = { Vec3( -size, 0.0f, -size ), Vec3( -size, 0.0f, size ), Vec3( size, 0.0f, size ), Vec3( size, 0.0f, -size ) };
	const std::vector<u32>  indices   = { 0, 1, 2, 0, 2, 3 };
	return new_unique<MeshCollider>( new_shared<CollisionMesh>( positions, indices ) );
}

shared<const CollisionHull> MakeHull()
{
	std::mt19937                          random( 4 );
	std::uniform_real_distribution<float> unit( -0.6f, 0.6f );
	std::vector<Vec3>                     points;
	for( int i = 0; i < 20; ++i )
	{
		points.push_back( Vec3( unit( random ), unit( random ), unit( random ) ) );
	}
	return new_shared<CollisionHull>( ConvexHull( points ) );
}

std::vector<ContactManifold> GetContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, float margin = 0.0f, const ShapePairFn& pairFn = nullptr )
{
	std::vector<ContactManifold> manifolds;
	AddWorldContacts( first, firstPose, second, secondPose, manifolds, margin, pairFn );
	return manifolds;
}

float GetDeepest( const std::vector<ContactManifold>& manifolds )
{
	float deepest = -FLT_MAX;
	for( const ContactManifold& manifold : manifolds )
	{
		deepest = Max( deepest, manifold.GetDepth() );
	}
	return deepest;
}

class CompoundContactsTests : public testing::Test
{
protected:
	// Note: Counts the collisions that its actor is told about
	struct Counter : public TestPhysicsEntity
	{
		void OnCollisionStarted( PhysicsActor& other ) override { ++started; }
		void OnCollisionEnded( PhysicsActor& other ) override { ++ended; }

		int started = 0;
		int ended   = 0;
	};

	PhysicsActor& Add( unique<Collider> collider, const RigidTransform& pose, BodyType type = BodyType::Dynamic )
	{
		m_Objects.push_back( &AddActor( m_World, std::move( collider ), pose, type ) );
		return *m_Objects.back();
	}

	PhysicsActor& AddFloor() { return Add( new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), MakePlace( Vec3( 0.0f, -0.5f, 0.0f ) ), BodyType::Static ); }

	void Step( int count = 1 )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( m_World.GetStepTime() * 1.0001f );
		}
	}

	PhysicsWorld               m_World;
	std::vector<PhysicsActor*> m_Objects;
};
} // namespace

TEST_F( CompoundContactsTests, OneShapeTouchesExactlyAsItDoesAlone )
{
	const shared<const CollisionHull>     hull = MakeHull();
	const HullCollider                    alone( hull );
	CompoundCollider                      compound;
	std::mt19937                          random( 7 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	compound.AddShape( new_unique<HullCollider>( hull ) );

	int touchingCount = 0;
	for( int i = 0; i < 500; ++i )
	{
		const Quat                         turn = GetQuatFromEuler( Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f ) );
		const RigidTransform               otherPose( Vec3( unit( random ), unit( random ), unit( random ) ), turn );
		const std::vector<ContactManifold> expected = GetContacts( alone, RigidTransform::V_Identity, alone, otherPose, 0.05f );
		const std::vector<ContactManifold> contacts = GetContacts( compound, RigidTransform::V_Identity, alone, otherPose, 0.05f );
		ASSERT_EQ( contacts.size(), expected.size() );
		if( expected.empty() )
			continue;

		++touchingCount;
		EXPECT_TRUE( contacts[0].normal == expected[0].normal );
		ASSERT_EQ( contacts[0].pointCount, expected[0].pointCount );
		for( u32 j = 0; j < expected[0].pointCount; ++j )
		{
			EXPECT_TRUE( contacts[0].points[j].position == expected[0].points[j].position );
			EXPECT_EQ( contacts[0].points[j].depth, expected[0].points[j].depth );
		}
	}
	EXPECT_GT( touchingCount, 100 );
}

TEST_F( CompoundContactsTests, TwoHalvesOfABoxTouchLikeTheWholeOne )
{
	const Vec3 halfSize( 1.0f, 0.3f, 0.5f );
	for( const float turn : { 0.0f, 25.0f } )
	{
		const RigidTransform           pose( Vec3( 0.2f, 0.59f, 0.1f ), GetQuatFromEuler( Vec3( 0.0f, turn, 0.0f ) ) );
		const unique<CompoundCollider> twoBoxes = MakeTwoBoxes( halfSize );
		const BoxCollider              oneBox( halfSize );
		const RigidTransform           wholePose = pose * MakePlace( Vec3( 0.0f, -halfSize.y, 0.0f ) );
		const BoxCollider              box( Vec3( 5.0f, 1.0f, 5.0f ) );
		const unique<MeshCollider>     mesh = MakeMeshFloor( 5.0f );
		for( const bool bMesh : { false, true } )
		{
			const Collider&                    floorCollider = bMesh ? static_cast<const Collider&>( *mesh ) : box;
			const RigidTransform               floorPose     = bMesh ? RigidTransform::V_Identity : MakePlace( Vec3( 0.0f, -1.0f, 0.0f ) );
			const std::vector<ContactManifold> contacts      = GetContacts( *twoBoxes, pose, floorCollider, floorPose );
			const std::vector<ContactManifold> expected      = GetContacts( oneBox, wholePose, floorCollider, floorPose );
			ASSERT_EQ( contacts.size(), 1u );
			ASSERT_EQ( expected.size(), 1u );
			EXPECT_TRUE( IsClose( contacts[0].normal, expected[0].normal, 1e-4f ) );
			ASSERT_EQ( contacts[0].pointCount, 4u );
			for( const ContactPoint& point : contacts[0].points )
			{
				float nearest = FLT_MAX;
				for( const ContactPoint& other : expected[0].points )
				{
					nearest = Min( nearest, point.position.Distance( other.position ) );
				}
				EXPECT_LT( nearest, 1e-3f );
				EXPECT_NEAR( point.depth, 0.01f, 1e-4f );
			}
		}
	}
}

TEST_F( CompoundContactsTests, EachPointIsOneOfItsShapes )
{
	std::mt19937                          random( 9 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	auto                                  makePoseFn = [&]( float reach ) {
		const Vec3 position( unit( random ), unit( random ), unit( random ) );
		return RigidTransform( position * Scalar( reach ), GetQuatFromEuler( Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f ) ) );
	};
	const shared<const CollisionHull>      hull      = MakeHull();
	std::function<unique<Collider>( int )> makeAnyFn = [&]( int kind ) -> unique<Collider> {
		switch( kind )
		{
		case 0:
			return new_unique<SphereCollider>( 0.5f );
		case 1:
			return new_unique<BoxCollider>( Vec3( 0.5f, 0.3f, 0.7f ) );
		case 2:
			return new_unique<CapsuleCollider>( 0.3f, 0.5f );
		case 3:
			return new_unique<CylinderCollider>( 0.4f, 0.5f );
		case 4:
			return new_unique<HullCollider>( hull );
		case 5:
			return MakeMeshFloor( 2.0f );
		default:
			break;
		}
		unique<CompoundCollider> compound = new_unique<CompoundCollider>();
		for( int i = 0; i < 4; ++i )
		{
			compound->AddShape( makeAnyFn( ( kind + i ) % 5 ), makePoseFn( 1.0f ) );
		}
		return compound;
	};

	int touchingCount = 0;
	int pointCount    = 0;
	int missingCount  = 0;
	for( int i = 0; i < 1400; ++i )
	{
		SCOPED_TRACE( i );
		const unique<Collider>             compound   = makeAnyFn( 6 + i % 5 );
		const unique<Collider>             other      = makeAnyFn( i % 7 );
		const float                        margin     = i % 2 == 0 ? 0.0f : 0.05f;
		const RigidTransform               firstPose  = makePoseFn( 1.5f );
		const RigidTransform               secondPose = makePoseFn( 1.0f );
		const std::vector<ContactManifold> contacts   = GetContacts( *compound, firstPose, *other, secondPose, margin );
		const std::vector<ContactManifold> flipped    = GetContacts( *other, secondPose, *compound, firstPose, margin );
		std::vector<ContactManifold>       ofShapes;
		std::vector<ContactManifold>       ofShapesFlipped;
		for( u32 j = 0; j < compound->GetShapeCount(); ++j )
		{
			for( u32 k = 0; k < other->GetShapeCount(); ++k )
			{
				AddWorldContacts( compound->GetShape( j ), compound->FindShapePose( firstPose, j ), other->GetShape( k ), other->FindShapePose( secondPose, k ), ofShapes, margin );
				AddWorldContacts( other->GetShape( k ), other->FindShapePose( secondPose, k ), compound->GetShape( j ), compound->FindShapePose( firstPose, j ), ofShapesFlipped, margin );
			}
		}

		ASSERT_EQ( contacts.empty(), ofShapes.empty() );
		ASSERT_EQ( flipped.empty(), ofShapes.empty() );
		if( ofShapes.empty() )
			continue;

		// Note: The points that are left out are never the deepest ones
		++touchingCount;
		EXPECT_NEAR( GetDeepest( contacts ), GetDeepest( ofShapes ), 2e-3f );
		EXPECT_NEAR( GetDeepest( flipped ), GetDeepest( ofShapesFlipped ), 2e-3f );
		std::set<ContactFeature> features;
		for( const ContactManifold& contact : contacts )
		{
			for( u32 j = 0; j < contact.pointCount; ++j )
			{
				const ContactPoint& point = contact.points[j];
				EXPECT_LT( point.feature.firstShape, compound->GetShapeCount() );
				EXPECT_LT( point.feature.secondShape, other->GetShapeCount() );
				features.insert( point.feature );

				// Note: Each contact is found in the space of its first collider. The rounding can move a point along a curve
				constexpr float kMaxAlong = 3e-3f;
				constexpr float kMaxDepth = 1e-4f;
				bool            bFound    = false;
				for( const ContactManifold& shape : ofShapes )
				{
					for( u32 k = 0; k < shape.pointCount; ++k )
					{
						bFound |= IsClose( shape.points[k].position, point.position, kMaxAlong ) && fabsf( shape.points[k].depth - point.depth ) < kMaxDepth && shape.normal.Dot( contact.normal ) >= ContactManifold::kSameNormalCos;
					}
				}
				++pointCount;
				missingCount += bFound ? 0 : 1;
			}
		}
	}
	EXPECT_GT( touchingCount, 400 );

	// Note: When there are two equally good ways to touch, the rounding can choose either. The points of a rim are looked for along the axes of the
	// first collider, which can be the compound's or its shape's, so one of them can have one more point
	EXPECT_LT( missingCount, pointCount / 200 );
}

TEST_F( CompoundContactsTests, NothingTouchesItsGap )
{
	const unique<CompoundCollider> compound = MakeTable();
	const BoxCollider              box( Vec3( 0.6f, 0.3f, 0.6f ) );
	RigidTransform                 underPose = MakePlace( Vec3( 0.0f, 0.4f, 0.0f ) );
	EXPECT_TRUE( GetContacts( *compound, RigidTransform::V_Identity, box, underPose ).empty() );
	EXPECT_FALSE( AreTouching( box, underPose, *compound, RigidTransform::V_Identity ) );
	underPose = MakePlace( Vec3( 0.3f, 0.4f, 0.3f ) );
	EXPECT_TRUE( AreTouching( box, underPose, *compound, RigidTransform::V_Identity ) );
	EXPECT_TRUE( GetContacts( CompoundCollider(), RigidTransform::V_Identity, box, underPose ).empty() );
}

TEST_F( CompoundContactsTests, ABoxFallsBetweenTheLegsOfATable )
{
	// Note: The table is upside down, with its legs up
	AddFloor();
	Add( MakeTable(), RigidTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 180.0f, 0.0f, 0.0f ) ) ), BodyType::Static );
	PhysicsActor& box = Add( new_unique<BoxCollider>( Vec3( 0.3f, 0.2f, 0.3f ) ), MakePlace( Vec3( 0.0f, 2.0f, 0.0f ) ) );
	Step( 120 );
	EXPECT_NEAR( box.GetCentroid().y, 0.4f, 1e-2f );
}

TEST_F( CompoundContactsTests, ATableRestsOnItsFourLegs )
{
	AddFloor();
	PhysicsActor& table = Add( MakeTable(), MakePlace( Vec3( 0.0f, 0.02f, 0.0f ) ) );
	Step( 120 );

	auto getFeaturesFn = [this]() {
		std::set<ContactFeature> features;
		for( const Contact& contact : m_World.GetContacts() )
		{
			for( u32 i = 0; i < contact.manifold.pointCount; ++i )
			{
				features.insert( contact.manifold.points[i].feature );
			}
		}
		return features;
	};
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	const RigidTransform           pose     = table.GetPose();
	const std::set<ContactFeature> features = getFeaturesFn();
	std::set<u32>                  legs;
	for( const ContactFeature& feature : features )
	{
		legs.insert( feature.secondShape );
	}
	EXPECT_EQ( legs, ( std::set<u32>{ 1, 2, 3, 4 } ) );
	for( int i = 0; i < 300; ++i )
	{
		Step();
		ASSERT_EQ( getFeaturesFn(), features ) << i;
	}
	EXPECT_LT( table.GetPose().position.Distance( pose.position ), 1e-4f );
	EXPECT_NEAR( pose.position.y, 0.0f, 2e-3f );
}

// Note: Like a table that loses two of its legs
TEST_F( CompoundContactsTests, WithoutAShapeItFallsToThatSide )
{
	AddFloor();
	PhysicsActor& table = Add( MakeTable(), MakePlace( Vec3::V_Zero ) );
	Step( 30 );
	const RigidTransform     pose   = table.GetPose();
	unique<CompoundCollider> broken = MakeTable();
	broken->RemoveShape( 4 );
	broken->RemoveShape( 3 );
	table.SetCollider( std::move( broken ) );
	EXPECT_EQ( table.GetPose(), pose );
	Step( 120 );

	// Note: The legs that it lost were at positive X
	EXPECT_LT( TransformPoint( table.GetPose(), Vec3( 1.0f, 0.9f, 0.0f ) ).y, 0.2f );
	EXPECT_LT( GetDeepest( GetContacts( table.GetCollider(), table.GetPose(), m_Objects[0]->GetCollider(), m_Objects[0]->GetPose() ) ), 5e-3f );
}

// Note: Sliding over the line between two shapes has to be like sliding on a single box
TEST_F( CompoundContactsTests, NothingTripsWhereTwoShapesMeet )
{
	const Vec3                              floorSize( 10.0f, 0.5f, 2.0f );
	const shared<const CollisionHull>       boxHull = new_shared<CollisionHull>( ConvexHull( std::vector<Vec3>{ Vec3( -0.3f, -0.3f, -0.3f ), Vec3( 0.3f, -0.3f, -0.3f ), Vec3( -0.3f, 0.3f, -0.3f ), Vec3( 0.3f, 0.3f, -0.3f ), Vec3( -0.3f, -0.3f, 0.3f ), Vec3( 0.3f, -0.3f, 0.3f ), Vec3( -0.3f, 0.3f, 0.3f ), Vec3( 0.3f, 0.3f, 0.3f ) } ) );
	const Quat                              lying   = GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) );
	const std::vector<std::pair<int, Quat>> cases   = { { 0, Quat::V_Identity }, { 1, Quat::V_Identity }, { 1, GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ) }, { 2, lying }, { 3, lying }, { 3, Quat::V_Identity }, { 4, Quat::V_Identity } };
	for( const auto& [kind, rotation] : cases )
	{
		for( const float speed : { 1.0f, 4.0f } )
		{
			SCOPED_TRACE( testing::Message() << kind << " at " << speed );
			Vec3  ends[2];
			Vec3  velocities[2];
			float highest[2] = { -FLT_MAX, -FLT_MAX };
			for( const bool bShapes : { false, true } )
			{
				PhysicsWorld     world;
				unique<Collider> floor = bShapes ? unique<Collider>( MakeTwoBoxes( floorSize ) ) : new_unique<BoxCollider>( floorSize );
				unique<Collider> collider;
				if( kind == 0 )
					collider = new_unique<SphereCollider>( 0.3f );
				else if( kind == 1 )
					collider = new_unique<BoxCollider>( Vec3( 0.3f, 0.3f, 0.3f ) );
				else if( kind == 2 )
					collider = new_unique<CapsuleCollider>( 0.3f, 0.4f );
				else if( kind == 3 )
					collider = new_unique<CylinderCollider>( 0.3f, 0.3f );
				else
					collider = new_unique<HullCollider>( boxHull );
				floor->SetFriction( 0.1f );
				collider->SetFriction( 0.1f );
				AddActor( world, std::move( floor ), MakePlace( Vec3( 0.0f, bShapes ? 0.0f : -floorSize.y, 0.0f ) ), BodyType::Static );
				PhysicsActor& body = AddActor( world, std::move( collider ), RigidTransform( Vec3( -0.9f, 0.3f, 0.1f ), rotation ) );
				body.SetLinearVelocity( Vec3( speed, 0.0f, 0.0f ) );
				for( int i = 0; i < 120; ++i )
				{
					world.Update( world.GetStepTime() * 1.0001f );
					highest[bShapes] = Max( highest[bShapes], body.GetCentroid().y );
				}
				ends[bShapes]       = body.GetCentroid();
				velocities[bShapes] = body.GetLinearVelocity();
			}

			// Note: A capsule moves a bit to the sides on both floors
			EXPECT_TRUE( IsClose( ends[1], ends[0], 0.05f ) ) << ends[0].x << " " << ends[0].y << " " << ends[0].z << " and " << ends[1].x << " " << ends[1].y << " " << ends[1].z;
			EXPECT_TRUE( IsClose( velocities[1], velocities[0], 0.05f ) );
			EXPECT_NEAR( highest[1], highest[0], 1e-3f );
		}
	}
}

// Note: One of the shapes is higher than the others, and still stops what hits it
TEST_F( CompoundContactsTests, AShapeThatSticksOutStillStopsABox )
{
	unique<CompoundCollider> floor = MakeTwoBoxes( Vec3( 10.0f, 0.5f, 2.0f ) );
	floor->SetShapePose( 1, MakePlace( Vec3( 5.0f, -0.4f, 0.0f ) ) );
	Add( std::move( floor ), MakePlace( Vec3::V_Zero ), BodyType::Static );
	PhysicsActor& box = Add( new_unique<BoxCollider>( Vec3( 0.3f, 0.3f, 0.3f ) ), MakePlace( Vec3( -1.0f, 0.3f, 0.0f ) ) );
	box.SetFriction( 0.0f );
	box.SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	Step( 120 );
	EXPECT_LT( box.GetCentroid().x, -0.29f );
}

TEST_F( CompoundContactsTests, AShapeOnlyTouchesWhatItsFlagsSay )
{
	// Note: The box collides with the world, and the ball inside it with bullets
	unique<CompoundCollider> character = new_unique<CompoundCollider>();
	character->AddShape( new_unique<BoxCollider>( Vec3( 1.0f, 1.0f, 1.0f ) ) );
	character->AddShape( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( 0.0f, 0.4f, 0.0f ) ), 0.0f );
	character->SetShapeFlags( 0, MakeFlags( kWorldType, kWorldType ) );
	character->SetShapeFlags( 1, MakeFlags( kBulletType, kBulletType ) );
	const float mass = character->GetMassProperties().volume;
	EXPECT_NEAR( mass, 8.0f, 1e-4f );

	PhysicsActor& floor = AddFloor();
	floor.SetCollisionFlags( MakeFlags( kWorldType, CollisionFlags::kAll ) );
	PhysicsActor& body = Add( std::move( character ), MakePlace( Vec3( 0.0f, 1.0f, 0.0f ) ) );
	Step( 60 );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	for( u32 i = 0; i < m_World.GetContacts()[0].manifold.pointCount; ++i )
	{
		EXPECT_EQ( m_World.GetContacts()[0].manifold.points[i].feature.secondShape, 0u );
	}

	const Ray   ray( Vec3( 0.0f, 1.4f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) );
	QueryHit    hit;
	QueryFilter filter;
	ASSERT_TRUE( m_World.Raycast( ray, 10.0f, hit, filter ) );
	EXPECT_EQ( hit.actor, &body );
	EXPECT_EQ( hit.shape, 0u );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-2f );
	filter.types = kBulletType;
	ASSERT_TRUE( m_World.Raycast( ray, 10.0f, hit, filter ) );
	EXPECT_EQ( hit.shape, 1u );
	EXPECT_NEAR( hit.distance, 4.5f, 1e-2f );
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 5.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	EXPECT_NE( hit.actor, &body );
	EXPECT_EQ( hit.shape, 0u );
	filter.ignored = &body;
	EXPECT_FALSE( m_World.Raycast( ray, 10.0f, hit, filter ) );

	// Note: Hits the corner of the box, away from the ball
	filter = QueryFilter();
	const SphereCollider ball( 0.2f );
	const RigidTransform cornerPose = MakePlace( Vec3( 0.9f, 1.9f, 0.9f ) );
	EXPECT_EQ( m_World.Overlap( ball, cornerPose, filter ).size(), 1u );
	filter.types = kBulletType;
	EXPECT_TRUE( m_World.Overlap( ball, cornerPose, filter ).empty() );
}

TEST_F( CompoundContactsTests, OneShapeCanPushWhileAnotherDetects )
{
	unique<CompoundCollider> lamp = new_unique<CompoundCollider>();
	lamp->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	lamp->AddShape( new_unique<SphereCollider>( 2.0f ), RigidTransform(), 0.0f );
	lamp->SetShapeFlags( 1, MakeFlags( 1, 0, CollisionFlags::kAll ) );
	Counter counter;
	AddFloor();
	PhysicsActor& object = Add( std::move( lamp ), MakePlace( Vec3( 0.0f, 0.5f, 0.0f ) ) );
	object.SetEntity( &counter );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 1u );
	EXPECT_EQ( counter.started, 1 );

	// Note: The ball is near enough to touch the zone, but not the other shapes
	PhysicsActor& ball = Add( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( 2.0f, 0.5f, 0.0f ) ) );
	Step( 30 );
	EXPECT_NEAR( object.GetCentroid().y, 0.5f, 1e-2f );
	EXPECT_NEAR( ball.GetCentroid().x, 2.0f, 1e-2f );
	EXPECT_EQ( counter.started, 2 );
	EXPECT_EQ( counter.ended, 0 );
}

TEST_F( CompoundContactsTests, ManyShapesAreOneCollision )
{
	m_World.SetGravity( Vec3::V_Zero );
	unique<CompoundCollider> table = MakeTable();
	table->SetCollisionFlags( MakeFlags( 1, 0, CollisionFlags::kAll ) );
	Counter counter;
	Add( std::move( table ), MakePlace( Vec3( 0.0f, -0.05f, 0.0f ) ) ).SetEntity( &counter );
	AddFloor();
	Step( 5 );
	EXPECT_EQ( counter.started, 1 );
	EXPECT_EQ( counter.ended, 0 );

	// Note: First only two of its legs touch, and then none
	m_Objects[0]->SetInterpolatedPose( MakePlace( Vec3( 20.0f, -0.05f, 0.0f ) ) );
	Step( 5 );
	EXPECT_EQ( counter.ended, 0 );
	m_Objects[0]->SetInterpolatedPose( MakePlace( Vec3( 0.0f, 3.0f, 0.0f ) ) );
	Step( 5 );
	EXPECT_EQ( counter.started, 1 );
	EXPECT_EQ( counter.ended, 1 );
}
