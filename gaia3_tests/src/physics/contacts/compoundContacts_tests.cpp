#include "testAsserts.h"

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
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/contacts.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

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

// Note: As wide as two boxes side by side along X, its top at 0
unique<CompoundCollider> MakeTwoBoxes( const Vec3& halfSize )
{
	const float              half     = halfSize.x * 0.5f;
	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	compound->AddShape( new_unique<BoxCollider>( Vec3( half, halfSize.y, halfSize.z ) ), MakePlace( Vec3( -half, -halfSize.y, 0.0f ) ) );
	compound->AddShape( new_unique<BoxCollider>( Vec3( half, halfSize.y, halfSize.z ) ), MakePlace( Vec3( half, -halfSize.y, 0.0f ) ) );
	return compound;
}

// Note: One unit tall from its feet, with its top first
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

void Place( Collider& collider, const RigidTransform& pose )
{
	collider.SetPose( pose );
	collider.PlaceShapes();
}

std::vector<ContactManifold> GetContacts( const Collider& first, const Collider& second, float margin = 0.0f, const ContactFilterFn& filterFn = nullptr )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, second, manifolds, margin, filterFn );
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
	struct Object
	{
		RigidBody        body;
		unique<Collider> collider;
	};

	// Note: Counts what its collider is told
	struct Counter : public ColliderListener
	{
		void OnCollisionStarted( Collider& collider, Collider& other ) override { ++started; }
		void OnCollisionEnded( Collider& collider, Collider& other ) override { ++ended; }

		int started = 0;
		int ended   = 0;
	};

	Object& Add( unique<Collider> collider, const RigidTransform& pose, BodyType type = BodyType::Dynamic )
	{
		Object& object  = *m_Objects.emplace_back( new_unique<Object>() );
		object.collider = std::move( collider );
		object.body.SetType( type );
		object.body.SetMassProperties( 1.0f, object.collider->GetMassProperties() );
		object.body.Place( pose );
		object.collider->SetBody( &object.body );
		m_World.AddBody( &object.body );
		m_World.AddCollider( object.collider.get() );
		return object;
	}

	Object& AddFloor() { return Add( new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), MakePlace( Vec3( 0.0f, -0.5f, 0.0f ) ), BodyType::Static ); }

	void Step( int count = 1 )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( m_World.GetStepTime() * 1.0001f );
		}
	}

	std::vector<unique<Object>> m_Objects;
	PhysicsWorld                m_World;
};
} // namespace

TEST_F( CompoundContactsTests, OneShapeTouchesExactlyAsItDoesAlone )
{
	const shared<const CollisionHull>     hull = MakeHull();
	const HullCollider                    alone( hull );
	HullCollider                          other( hull );
	CompoundCollider                      compound;
	std::mt19937                          random( 7 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	compound.AddShape( new_unique<HullCollider>( hull ) );

	int touchingCount = 0;
	for( int i = 0; i < 500; ++i )
	{
		const Quat turn = GetQuatFromEuler( Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f ) );
		other.SetPose( RigidTransform( Vec3( unit( random ), unit( random ), unit( random ) ), turn ) );

		const std::vector<ContactManifold> expected = GetContacts( alone, other, 0.05f );
		const std::vector<ContactManifold> contacts = GetContacts( compound, other, 0.05f );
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
		const RigidTransform     pose( Vec3( 0.2f, 0.59f, 0.1f ), GetQuatFromEuler( Vec3( 0.0f, turn, 0.0f ) ) );
		unique<CompoundCollider> halves = MakeTwoBoxes( halfSize );
		BoxCollider              whole( halfSize );
		Place( *halves, pose );
		Place( whole, pose * MakePlace( Vec3( 0.0f, -halfSize.y, 0.0f ) ) );

		BoxCollider box( Vec3( 5.0f, 1.0f, 5.0f ) );
		box.SetPose( MakePlace( Vec3( 0.0f, -1.0f, 0.0f ) ) );
		const unique<MeshCollider> mesh = MakeMeshFloor( 5.0f );
		for( const Collider* floor : { static_cast<const Collider*>( &box ), static_cast<const Collider*>( mesh.get() ) } )
		{
			const std::vector<ContactManifold> contacts = GetContacts( *halves, *floor );
			const std::vector<ContactManifold> expected = GetContacts( whole, *floor );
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
	for( int i = 0; i < 1400; ++i )
	{
		SCOPED_TRACE( i );
		const unique<Collider> compound = makeAnyFn( 6 + i % 5 );
		const unique<Collider> other    = makeAnyFn( i % 7 );
		const float            margin   = i % 2 == 0 ? 0.0f : 0.05f;
		Place( *compound, makePoseFn( 1.5f ) );
		Place( *other, makePoseFn( 1.0f ) );

		const std::vector<ContactManifold> contacts = GetContacts( *compound, *other, margin );
		const std::vector<ContactManifold> flipped  = GetContacts( *other, *compound, margin );
		std::vector<ContactManifold>       ofShapes;
		std::vector<ContactManifold>       ofShapesFlipped;
		for( u32 j = 0; j < compound->GetShapeCount(); ++j )
		{
			for( u32 k = 0; k < other->GetShapeCount(); ++k )
			{
				AddContacts( compound->GetShape( j ), other->GetShape( k ), ofShapes, margin );
				AddContacts( other->GetShape( k ), compound->GetShape( j ), ofShapesFlipped, margin );
			}
		}

		ASSERT_EQ( contacts.empty(), ofShapes.empty() );
		ASSERT_EQ( flipped.empty(), ofShapes.empty() );
		if( ofShapes.empty() )
			continue;

		// Note: What is left out is always shallower than something that stays
		++touchingCount;
		EXPECT_NEAR( GetDeepest( contacts ), GetDeepest( ofShapes ), 2e-3f );
		EXPECT_NEAR( GetDeepest( flipped ), GetDeepest( ofShapesFlipped ), 2e-3f );
		std::set<ContactFeature> features;
		for( const ContactManifold& contact : contacts )
		{
			for( u32 j = 0; j < contact.pointCount; ++j )
			{
				const ContactPoint& point = contact.points[j];
				EXPECT_LT( CompoundCollider::GetFeatureShape( point.feature.first ), compound->GetShapeCount() );
				features.insert( point.feature );

				bool bFound = false;
				for( const ContactManifold& shape : ofShapes )
				{
					for( u32 k = 0; k < shape.pointCount; ++k )
					{
						bFound |= shape.points[k].position == point.position && shape.points[k].depth == point.depth && shape.normal.Dot( contact.normal ) >= ContactManifold::kSameNormalCos;
					}
				}
				EXPECT_TRUE( bFound );
			}
		}
	}
	EXPECT_GT( touchingCount, 400 );
}

TEST_F( CompoundContactsTests, NothingTouchesItsGap )
{
	unique<CompoundCollider> table = MakeTable();
	EXPECT_TRUE( GetContacts( *table, BoxCollider( Vec3( 0.5f, 0.5f, 0.5f ) ) ).empty() );
	table->PlaceShapes();

	BoxCollider under( Vec3( 0.6f, 0.3f, 0.6f ) );
	under.SetPose( MakePlace( Vec3( 0.0f, 0.4f, 0.0f ) ) );
	EXPECT_TRUE( GetContacts( *table, under ).empty() );
	EXPECT_FALSE( AreTouching( under, *table ) );
	under.SetPose( MakePlace( Vec3( 0.3f, 0.4f, 0.3f ) ) );
	EXPECT_TRUE( AreTouching( under, *table ) );
	EXPECT_TRUE( GetContacts( CompoundCollider(), under ).empty() );
}

TEST_F( CompoundContactsTests, ABoxFallsBetweenTheLegsOfATable )
{
	// Note: Upside down, with its legs up
	AddFloor();
	Add( MakeTable(), RigidTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 180.0f, 0.0f, 0.0f ) ) ), BodyType::Static );
	Object& box = Add( new_unique<BoxCollider>( Vec3( 0.3f, 0.2f, 0.3f ) ), MakePlace( Vec3( 0.0f, 2.0f, 0.0f ) ) );
	Step( 120 );
	EXPECT_NEAR( box.body.GetCentroid().y, 0.4f, 1e-2f );
}

TEST_F( CompoundContactsTests, ATableRestsOnItsFourLegs )
{
	AddFloor();
	Object& table = Add( MakeTable(), MakePlace( Vec3( 0.0f, 0.02f, 0.0f ) ) );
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
	const RigidTransform           pose     = table.body.GetPose();
	const std::set<ContactFeature> features = getFeaturesFn();
	std::set<u32>                  legs;
	for( const ContactFeature& feature : features )
	{
		legs.insert( CompoundCollider::GetFeatureShape( feature.second ) );
	}
	EXPECT_EQ( legs, ( std::set<u32>{ 1, 2, 3, 4 } ) );
	for( int i = 0; i < 300; ++i )
	{
		Step();
		ASSERT_EQ( getFeaturesFn(), features ) << i;
	}
	EXPECT_LT( table.body.GetPose().position.Distance( pose.position ), 1e-4f );
	EXPECT_NEAR( pose.position.y, 0.0f, 2e-3f );
}

// Note: As if the table lost two of its legs
TEST_F( CompoundContactsTests, WithoutAShapeItFallsToThatSide )
{
	AddFloor();
	Object& table    = Add( MakeTable(), MakePlace( Vec3::V_Zero ) );
	auto&   compound = static_cast<CompoundCollider&>( *table.collider );
	Step( 30 );
	const RigidTransform pose = table.body.GetPose();
	compound.RemoveShape( 4 );
	compound.RemoveShape( 3 );
	table.body.SetMassProperties( 1.0f, compound.GetMassProperties() );
	EXPECT_EQ( table.body.GetPose(), pose );
	Step( 120 );

	// Note: Its legs on that side were the ones at positive X
	EXPECT_LT( TransformPoint( table.body.GetPose(), Vec3( 1.0f, 0.9f, 0.0f ) ).y, 0.2f );
	EXPECT_LT( GetDeepest( GetContacts( compound, *m_Objects[0]->collider ) ), 5e-3f );
}

// Note: Over the line between two shapes, like on the whole box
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
				RigidBody        floorBody;
				RigidBody        body;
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
				floorBody.SetType( BodyType::Static );
				floorBody.Place( MakePlace( Vec3( 0.0f, bShapes ? 0.0f : -floorSize.y, 0.0f ) ) );
				floor->SetBody( &floorBody );
				floor->SetFriction( 0.1f );
				body.SetMassProperties( 1.0f, collider->GetMassProperties() );
				body.Place( RigidTransform( Vec3( -0.9f, 0.3f, 0.1f ), rotation ) );
				body.SetLinearVelocity( Vec3( speed, 0.0f, 0.0f ) );
				collider->SetBody( &body );
				collider->SetFriction( 0.1f );
				world.AddBody( &floorBody );
				world.AddBody( &body );
				world.AddCollider( floor.get() );
				world.AddCollider( collider.get() );
				for( int i = 0; i < 120; ++i )
				{
					world.Update( world.GetStepTime() * 1.0001f );
					highest[bShapes] = Max( highest[bShapes], body.GetCentroid().y );
				}
				ends[bShapes]       = body.GetCentroid();
				velocities[bShapes] = body.GetLinearVelocity();
			}

			// Note: A capsule wobbles to its sides on both
			EXPECT_TRUE( IsClose( ends[1], ends[0], 0.05f ) ) << ends[0].x << " " << ends[0].y << " " << ends[0].z << " and " << ends[1].x << " " << ends[1].y << " " << ends[1].z;
			EXPECT_TRUE( IsClose( velocities[1], velocities[0], 0.05f ) );
			EXPECT_NEAR( highest[1], highest[0], 1e-3f );
		}
	}
}

// Note: A step as high as one of its shapes still stops what hits it
TEST_F( CompoundContactsTests, AShapeThatSticksOutStillStopsABox )
{
	unique<CompoundCollider> floor = MakeTwoBoxes( Vec3( 10.0f, 0.5f, 2.0f ) );
	floor->SetShapePose( 1, MakePlace( Vec3( 5.0f, -0.4f, 0.0f ) ) );
	Add( std::move( floor ), MakePlace( Vec3::V_Zero ), BodyType::Static );
	Object& box = Add( new_unique<BoxCollider>( Vec3( 0.3f, 0.3f, 0.3f ) ), MakePlace( Vec3( -1.0f, 0.3f, 0.0f ) ) );
	box.collider->SetFriction( 0.0f );
	box.body.SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	Step( 120 );
	EXPECT_LT( box.body.GetCentroid().x, -0.29f );
}

TEST_F( CompoundContactsTests, AShapeOnlyTouchesWhatItsFlagsSay )
{
	// Note: The box is for the world, and the ball inside it for bullets
	unique<CompoundCollider> character = new_unique<CompoundCollider>();
	character->AddShape( new_unique<BoxCollider>( Vec3( 1.0f, 1.0f, 1.0f ) ) );
	character->AddShape( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( 0.0f, 0.4f, 0.0f ) ), 0.0f );
	character->SetShapeFlags( 0, MakeFlags( kWorldType, kWorldType ) );
	character->SetShapeFlags( 1, MakeFlags( kBulletType, kBulletType ) );
	const float mass = character->GetMassProperties().volume;
	EXPECT_NEAR( mass, 8.0f, 1e-4f );

	Object& floor = AddFloor();
	floor.collider->SetCollisionFlags( MakeFlags( kWorldType, CollisionFlags::kAll ) );
	Object& body = Add( std::move( character ), MakePlace( Vec3( 0.0f, 1.0f, 0.0f ) ) );
	Step( 60 );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	for( u32 i = 0; i < m_World.GetContacts()[0].manifold.pointCount; ++i )
	{
		EXPECT_EQ( CompoundCollider::GetFeatureShape( m_World.GetContacts()[0].manifold.points[i].feature.second ), 0u );
	}

	const Ray   ray( Vec3( 0.0f, 1.4f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) );
	QueryHit    hit;
	QueryFilter filter;
	ASSERT_TRUE( m_World.Raycast( ray, 10.0f, hit, filter ) );
	EXPECT_EQ( hit.collider, body.collider.get() );
	EXPECT_EQ( hit.shape, 0u );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-2f );
	filter.types = kBulletType;
	ASSERT_TRUE( m_World.Raycast( ray, 10.0f, hit, filter ) );
	EXPECT_EQ( hit.shape, 1u );
	EXPECT_NEAR( hit.distance, 4.5f, 1e-2f );
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 5.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	EXPECT_EQ( hit.shape, QueryHit::kNoShape );
	filter.ignored = body.collider.get();
	EXPECT_FALSE( m_World.Raycast( ray, 10.0f, hit, filter ) );

	// Note: On the corner of the box, away from the ball
	filter = QueryFilter();
	SphereCollider corner( 0.2f );
	corner.SetPose( MakePlace( Vec3( 0.9f, 1.9f, 0.9f ) ) );
	EXPECT_EQ( m_World.Overlap( corner, filter ).size(), 1u );
	filter.types = kBulletType;
	EXPECT_TRUE( m_World.Overlap( corner, filter ).empty() );
}

TEST_F( CompoundContactsTests, OneShapeCanPushWhileAnotherDetects )
{
	unique<CompoundCollider> lamp = new_unique<CompoundCollider>();
	lamp->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	lamp->AddShape( new_unique<SphereCollider>( 2.0f ), RigidTransform(), 0.0f );
	lamp->SetShapeFlags( 1, MakeFlags( 1, 0, CollisionFlags::kAll ) );
	Counter counter;
	AddFloor();
	Object& object = Add( std::move( lamp ), MakePlace( Vec3( 0.0f, 0.5f, 0.0f ) ) );
	object.collider->SetListener( &counter );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 1u );
	EXPECT_EQ( counter.started, 1 );

	// Note: Near enough for its zone, and not for the rest
	Object& ball = Add( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( 2.0f, 0.5f, 0.0f ) ) );
	Step( 30 );
	EXPECT_NEAR( object.body.GetCentroid().y, 0.5f, 1e-2f );
	EXPECT_NEAR( ball.body.GetCentroid().x, 2.0f, 1e-2f );
	EXPECT_EQ( counter.started, 2 );
	EXPECT_EQ( counter.ended, 0 );
}

TEST_F( CompoundContactsTests, ManyShapesAreOneCollision )
{
	m_World.SetGravity( Vec3::V_Zero );
	unique<CompoundCollider> table = MakeTable();
	table->SetCollisionFlags( MakeFlags( 1, 0, CollisionFlags::kAll ) );
	Counter counter;
	table->SetListener( &counter );
	Add( std::move( table ), MakePlace( Vec3( 0.0f, -0.05f, 0.0f ) ) );
	AddFloor();
	Step( 5 );
	EXPECT_EQ( counter.started, 1 );
	EXPECT_EQ( counter.ended, 0 );

	// Note: Still by two of its legs, and then by none
	m_Objects[0]->body.Place( MakePlace( Vec3( 20.0f, -0.05f, 0.0f ) ) );
	Step( 5 );
	EXPECT_EQ( counter.ended, 0 );
	m_Objects[0]->body.Place( MakePlace( Vec3( 0.0f, 3.0f, 0.0f ) ) );
	Step( 5 );
	EXPECT_EQ( counter.started, 1 );
	EXPECT_EQ( counter.ended, 1 );
}
