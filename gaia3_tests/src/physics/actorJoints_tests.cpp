#include "testActors.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>

#include <gtest/gtest.h>

#include <math.h>
#include <utility>
#include <vector>

namespace
{
RigidTransform MakePlace( const Vec3& position )
{
	return RigidTransform( position, Quat::V_Identity );
}

// Actors that are parents or children of others, or joined to them with a lock
class ActorJointsTests : public testing::Test
{
protected:
	static constexpr float kLinkLength = 0.4f;

	PhysicsActor& AddBox( const Vec3& position, const Vec3& halfSize = Vec3( 0.05f, 0.2f, 0.05f ), float mass = 1.0f )
	{
		return AddActor( m_World, new_unique<BoxCollider>( halfSize ), MakePlace( position ), BodyType::Dynamic, mass );
	}

	static unique<BallJoint> MakeBall( PhysicsActor* first, PhysicsActor& second, const Vec3& position )
	{
		return MakeJointAt<BallJoint>( first, &second, MakePlace( position ) );
	}

	// Note: The joint is halfway between both actors
	static unique<BallJoint> MakeBallBetween( PhysicsActor& first, PhysicsActor& second )
	{
		return MakeBall( &first, second, ( first.GetPose().position + second.GetPose().position ) * Scalar( 0.5f ) );
	}

	// Note: A chain that hangs from the world at top. Each link is a child of the one above
	std::vector<PhysicsActor*> AddChain( const Vec3& top, int count )
	{
		std::vector<PhysicsActor*> links;
		Vec3                       place = top;
		for( int i = 0; i < count; ++i )
		{
			PhysicsActor& link = AddBox( place - Vec3( 0.0f, kLinkLength * 0.5f, 0.0f ) );
			if( links.empty() )
			{
				link.AddJoint( MakeBall( nullptr, link, place ) );
			}
			else
			{
				links.back()->AddChild( link, MakeBall( links.back(), link, place ) );
			}
			links.push_back( &link );
			place -= Vec3( 0.0f, kLinkLength, 0.0f );
		}
		return links;
	}

	void RunSeconds( float seconds )
	{
		const int steps = static_cast<int>( roundf( seconds / m_World.GetStepTime() ) );
		for( int i = 0; i < steps; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	float GetMostStretched() const
	{
		float stretch = 0.0f;
		for( const Joint* joint : m_World.GetJoints() )
		{
			stretch = Max( stretch, ( joint->GetSecondWorldFrame().position - joint->GetFirstWorldFrame().position ).Length() );
		}
		return stretch;
	}

	PhysicsWorld m_World;
};

TEST_F( ActorJointsTests, AChainReadsFromTopToBottomAndBack )
{
	const std::vector<PhysicsActor*> links = AddChain( Vec3::V_Zero, 4 );
	EXPECT_EQ( links[0]->GetParent(), nullptr );
	EXPECT_EQ( links[0]->GetParentJoint(), nullptr );
	EXPECT_TRUE( links[3]->GetChildren().empty() );
	for( u64 i = 1; i < links.size(); ++i )
	{
		EXPECT_EQ( links[i]->GetParent(), links[i - 1] ) << i;
		ASSERT_EQ( links[i - 1]->GetChildren().size(), 1u ) << i;
		EXPECT_EQ( links[i - 1]->GetChildren()[0].actor, links[i] ) << i;
		EXPECT_EQ( links[i - 1]->GetChildren()[0].joint.get(), links[i]->GetParentJoint() ) << i;
	}

	// Note: The world has the joints in the order of the chain, so they are solved from the top
	const std::vector<Joint*> joints = m_World.GetJoints();
	ASSERT_EQ( joints.size(), 4u );
	for( u64 i = 0; i < joints.size(); ++i )
	{
		EXPECT_EQ( joints[i]->GetSecond(), &links[i]->GetBody() ) << i;
	}
	links[3]->SetVelocity( Vec3( 3.0f, 0.0f, 0.0f ), Vec3::V_Zero );
	RunSeconds( 2.0f );
	EXPECT_LT( GetMostStretched(), 0.005f );
}

TEST_F( ActorJointsTests, TheyAreAlwaysATree )
{
	const std::vector<PhysicsActor*> links = AddChain( Vec3::V_Zero, 3 );
	PhysicsActor&                    other = AddBox( Vec3( 2.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( other.CanAddChild( *links[0] ) );
	EXPECT_TRUE( links[2]->CanAddChild( other ) );
	EXPECT_FALSE( other.CanAddChild( *links[1] ) );
	EXPECT_FALSE( other.CanAddChild( other ) );
	EXPECT_FALSE( links[2]->CanAddChild( *links[0] ) );

	// Note: A child that isn't accepted is still joined, and the tree of parents doesn't change
	ExpectAsserts expected( 2 );
	other.AddChild( *links[1], MakeBallBetween( other, *links[1] ) );
	links[2]->AddChild( *links[0], MakeBallBetween( *links[2], *links[0] ) );
	EXPECT_EQ( links[1]->GetParent(), links[0] );
	EXPECT_EQ( links[0]->GetParent(), nullptr );
	EXPECT_TRUE( other.GetChildren().empty() );
	EXPECT_TRUE( links[2]->GetChildren().empty() );
	EXPECT_EQ( other.GetJointCount(), 1u );
	EXPECT_EQ( links[2]->GetJointCount(), 1u );
}

TEST_F( ActorJointsTests, ARingIsClosedWithALock )
{
	constexpr int   kCount  = 6;
	constexpr float kRadius = 0.5f;

	std::vector<PhysicsActor*> links;
	for( int i = 0; i < kCount; ++i )
	{
		const Quat turn = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 60.0f * static_cast<float>( i ) ) );
		links.push_back( &AddBox( turn.Rotate( Vec3( 0.0f, kRadius, 0.0f ) ), Vec3( 0.1f, 0.1f, 0.05f ) ) );
		if( i > 0 )
		{
			links[i - 1]->AddChild( *links[i], MakeBallBetween( *links[i - 1], *links[i] ) );
		}
	}
	links.back()->AddJoint( MakeBallBetween( *links.front(), *links.back() ) );
	links.front()->AddJoint( MakeBall( nullptr, *links.front(), Vec3( 0.0f, kRadius, 0.0f ) ) );
	EXPECT_EQ( links.front()->GetParent(), nullptr );
	EXPECT_EQ( m_World.GetJoints().size(), 7u );
	RunSeconds( 3.0f );
	EXPECT_LT( GetMostStretched(), 0.005f );
}

TEST_F( ActorJointsTests, ATableHangsFromFourChains )
{
	constexpr int   kLinks = 4;
	constexpr float kEnd   = -kLinkLength * static_cast<float>( kLinks );
	const Vec3      halfSize( 0.5f, 0.05f, 0.4f );

	std::vector<PhysicsActor*> lasts;
	PhysicsActor&              table = AddBox( Vec3( 0.0f, kEnd - halfSize.y, 0.0f ), halfSize, 10.0f );
	for( const float x : { -0.4f, 0.4f } )
	{
		for( const float z : { -0.3f, 0.3f } )
		{
			lasts.push_back( AddChain( Vec3( x, 0.0f, z ), kLinks ).back() );
			table.AddJoint( MakeBall( lasts.back(), table, Vec3( x, kEnd, z ) ) );
			EXPECT_TRUE( lasts.back()->GetChildren().empty() );
		}
	}
	EXPECT_EQ( table.GetParent(), nullptr );
	RunSeconds( 2.0f );
	EXPECT_TRUE( IsClose( table.GetPose().position, Vec3( 0.0f, kEnd - halfSize.y, 0.0f ), 0.01f ) );
	EXPECT_GT( table.GetPose().rotation.Rotate( Vec3::V_Up ).y, 0.9999f );

	// Note: The table tilts, but the other three ropes hold it
	table.RemoveJoint( table.GetJoint( 0 ) );
	RunSeconds( 5.0f );
	EXPECT_EQ( table.GetJointCount(), 3u );
	EXPECT_GT( table.GetPose().position.y, kEnd - 0.5f );
	EXPECT_LT( GetMostStretched(), 0.01f );

	m_World.DestroyActor( &table );
	EXPECT_EQ( m_World.GetJoints().size(), 16u );
	RunSeconds( 5.0f );
	for( const PhysicsActor* last : lasts )
	{
		EXPECT_LT( last->GetPose().position.y, kEnd + kLinkLength );
		EXPECT_GT( last->GetPose().position.y, kEnd );
	}
	EXPECT_LT( GetMostStretched(), 0.005f );
}

TEST_F( ActorJointsTests, ADoorSwingsTheSameAsAChild )
{
	const Vec3           halfSize( 0.5f, 1.0f, 0.03f );
	const Vec3           wallPlace( -5.0f, 0.0f, 0.0f );
	const RigidTransform hinge( Vec3( -halfSize.x, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	std::vector<float>   angles;
	for( const bool bChild : { false, true } )
	{
		PhysicsActor&     door  = AddBox( Vec3::V_Zero, halfSize, 10.0f );
		const HingeJoint& joint = door.AddJoint( MakeJointAt<HingeJoint>( nullptr, &door, hinge ) );
		if( bChild )
		{
			// Note: The door is a child of the wall, by a rope that is never tight
			PhysicsActor&       wall = AddActor( m_World, new_unique<BoxCollider>( halfSize ), MakePlace( wallPlace ), BodyType::Static );
			unique<SpringJoint> rope = MakeJointAt<SpringJoint>( &wall, &door, wallPlace, Vec3::V_Zero );
			rope->SetSpring( 0.0f, 0.0f );
			rope->SetRange( 0.0f, 50.0f );
			wall.AddChild( door, std::move( rope ) );
			EXPECT_EQ( door.GetParent(), &wall );
		}
		door.ApplyBodyImpulseAt( 0, Vec3( 0.0f, 0.0f, 5.0f ), Vec3( halfSize.x, 0.0f, 0.0f ) );
		RunSeconds( 1.0f );
		angles.push_back( joint.GetAngle() );
		DestroyActors( m_World );
	}
	EXPECT_GT( fabsf( angles[0] ), 0.5f );
	EXPECT_NEAR( angles[0], angles[1], 1e-4f );
}

TEST_F( ActorJointsTests, PlacingItTakesItsLocksToTheWorldAlong )
{
	const std::vector<PhysicsActor*> links = AddChain( Vec3::V_Zero, 2 );
	const Joint&                     held  = links[0]->GetJoint( 0 );
	RunSeconds( 1.0f );
	EXPECT_EQ( held.GetFirstWorldFrame().position, Vec3::V_Zero );

	links[0]->SetInterpolatedPose( RigidTransform( Vec3( 3.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	const Vec3 moved = held.GetFirstWorldFrame().position;
	EXPECT_TRUE( IsClose( moved, Vec3( 3.0f, 1.2f, 0.0f ), 1e-3f ) );
	EXPECT_LT( ( held.GetSecondWorldFrame().position - moved ).Length(), 1e-3f );

	// Note: Placing the parent doesn't place its children, but the joint brings them. The physics doesn't move the place of the joint
	RunSeconds( 5.0f );
	EXPECT_EQ( held.GetFirstWorldFrame().position, moved );
	EXPECT_LT( GetMostStretched(), 0.01f );
}

TEST_F( ActorJointsTests, RemovingAChildLeavesItFreeWithItsOwn )
{
	const std::vector<PhysicsActor*> links = AddChain( Vec3::V_Zero, 4 );
	RunSeconds( 1.0f );
	links[1]->RemoveChild( *links[2] );
	EXPECT_EQ( links[2]->GetParent(), nullptr );
	EXPECT_EQ( links[3]->GetParent(), links[2] );
	EXPECT_EQ( m_World.GetJoints().size(), 3u );
	RunSeconds( 1.0f );
	EXPECT_GT( links[1]->GetPose().position.y, -1.0f );
	EXPECT_LT( links[2]->GetPose().position.y, -4.0f );
	EXPECT_LT( GetMostStretched(), 0.005f );

	ExpectAsserts expected( 1 );
	links[0]->RemoveChild( *links[3] );
	EXPECT_EQ( links[3]->GetParent(), links[2] );
}

TEST_F( ActorJointsTests, DestroyingTheMiddleOfAChainLeavesTwo )
{
	const std::vector<PhysicsActor*> links = AddChain( Vec3::V_Zero, 5 );
	RunSeconds( 1.0f );
	m_World.DestroyActor( links[2] );
	EXPECT_TRUE( links[1]->GetChildren().empty() );
	EXPECT_EQ( links[3]->GetParent(), nullptr );
	EXPECT_EQ( links[4]->GetParent(), links[3] );
	EXPECT_EQ( m_World.GetJoints().size(), 3u );
	RunSeconds( 1.0f );
	EXPECT_LT( GetMostStretched(), 0.005f );
}

TEST_F( ActorJointsTests, AParentAndItsChildrenGoInAnyOrder )
{
	for( const bool bParentFirst : { true, false } )
	{
		PhysicsActor&              parent = AddBox( Vec3::V_Zero );
		std::vector<PhysicsActor*> children;
		for( int i = 0; i < 3; ++i )
		{
			children.push_back( &AddBox( Vec3( static_cast<float>( i ) - 1.0f, -1.0f, 0.0f ) ) );
			parent.AddChild( *children.back(), MakeBallBetween( parent, *children.back() ) );
		}
		RunSeconds( 0.1f );
		if( bParentFirst )
		{
			m_World.DestroyActor( &parent );
			for( const PhysicsActor* child : children )
			{
				EXPECT_EQ( child->GetParent(), nullptr );
			}
			m_World.DestroyActor( children[0] );
		}
		else
		{
			m_World.DestroyActor( children[0] );
			EXPECT_EQ( parent.GetChildren().size(), 2u );
			m_World.DestroyActor( &parent );
		}
		EXPECT_EQ( children[1]->GetParent(), nullptr );
		EXPECT_TRUE( m_World.GetJoints().empty() );
		RunSeconds( 0.1f );
		DestroyActors( m_World );
	}
}

TEST_F( ActorJointsTests, JointsOfOthersFollowABodyThatStartsAgain )
{
	auto makeBoxes = []( int count ) {
		unique<CompoundCollider> boxes = new_unique<CompoundCollider>();
		for( int i = 0; i < count; ++i )
		{
			boxes->AddShape( new_unique<BoxCollider>( Vec3( 0.2f, 0.2f, 0.2f ) ) );
		}
		return boxes;
	};
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetCollider( makeBoxes( 3 ), { 0, 1, 2 } );
	actor.AddJoint( new_unique<BallJoint>( &actor, 0, &actor, 1, RigidTransform() ) );
	actor.AddJoint( new_unique<BallJoint>( nullptr, 0, &actor, 2, RigidTransform() ) );
	PhysicsActor& child = AddBox( Vec3( 0.0f, -1.0f, 0.0f ) );
	PhysicsActor& other = AddBox( Vec3( 0.0f, 1.0f, 0.0f ) );
	actor.AddChild( child, new_unique<BallJoint>( &actor, 2, &child, 0, RigidTransform() ) );
	other.AddJoint( new_unique<BallJoint>( &actor, 1, &other, 0, RigidTransform() ) );

	// Note: Only removes the joint between the bodies of the actor that go away
	const RigidBody* third = &actor.GetBody( 2 );
	actor.SetCollider( makeBoxes( 3 ), { 0, 1, 2 } );
	EXPECT_EQ( &actor.GetBody( 2 ), third );
	EXPECT_EQ( m_World.GetJoints().size(), 3u );
	EXPECT_EQ( child.GetParent(), &actor );
	RunSeconds( 1.0f );

	// Note: Without a third body, its joint is also removed
	actor.SetCollider( makeBoxes( 2 ), { 0, 1 } );
	EXPECT_EQ( child.GetParent(), nullptr );
	EXPECT_TRUE( actor.GetChildren().empty() );
	EXPECT_EQ( m_World.GetJoints(), std::vector<Joint*>{ &other.GetJoint( 0 ) } );
	RunSeconds( 1.0f );
}
} // namespace
