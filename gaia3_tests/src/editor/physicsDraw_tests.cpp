#include "testAsserts.h"

#include <editor/debugDraw.h>
#include <editor/physicsDraw.h>
#include <math/conversions.h>
#include <math/matrixTransforms.h>
#include <math/topology/box.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <algorithm>

namespace
{
constexpr u64 kBoxLines = 12;

// A box falling onto another that never moves
class PhysicsDrawTests : public testing::Test
{
protected:
	void SetUp() override
	{
		m_Floor.SetPose( RigidTransform( Vec3( 0.0f, -1.0f, 0.0f ), Quat::V_Identity ) );
		m_Box.SetBody( &m_Body );
		m_World.AddBody( &m_Body );
		m_World.AddCollider( &m_Floor );
		m_World.AddCollider( &m_Box );
	}

	// Note: Those drawn over everything, as colliders and contacts are
	BoundingBox GetOverlayBounds() const
	{
		BoundingBox bounds;
		for( const EditorDebugDraw::Line& line : m_Draw.GetLines( false ) )
		{
			bounds.Add( line.from );
			bounds.Add( line.to );
		}
		return bounds;
	}

	Color GetColor()
	{
		m_Draw.Clear();
		DrawCollider( m_Draw, m_Box );
		return m_Draw.GetLines( false ).front().color;
	}

	// Note: Before the world, which must not outlive what it points to
	RigidBody       m_Body;
	BoxCollider     m_Floor;
	BoxCollider     m_Box;
	PhysicsWorld    m_World;
	EditorDebugDraw m_Draw;
};

// Note: side * side squares of two triangles each
shared<CollisionMesh> MakeGrid( u32 side )
{
	std::vector<Vec3> positions;
	std::vector<u32>  indices;
	for( u32 z = 0; z < side; ++z )
	{
		for( u32 x = 0; x < side; ++x )
		{
			const Vec3 corner( static_cast<float>( x ), 0.0f, static_cast<float>( z ) );
			const u32  first = static_cast<u32>( positions.size() );
			positions.insert( positions.end(), { corner, corner + Vec3( 0.0f, 0.0f, 1.0f ), corner + Vec3( 1.0f, 0.0f, 1.0f ), corner + Vec3( 1.0f, 0.0f, 0.0f ) } );
			indices.insert( indices.end(), { first, first + 1, first + 2, first, first + 2, first + 3 } );
		}
	}
	return new_shared<CollisionMesh>( positions, indices );
}
} // namespace

TEST_F( PhysicsDrawTests, ShowsOnlyWhatIsAskedFor )
{
	m_World.Update( m_World.GetStepTime() );
	DrawPhysicsWorld( m_Draw, m_World, {} );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() && m_Draw.GetLines( false ).empty() );

	DrawPhysicsWorld( m_Draw, m_World, { .bColliders = true } );
	EXPECT_EQ( m_Draw.GetLines( false ).size(), 2 * kBoxLines );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	m_Draw.Clear();
	m_World.RemoveCollider( &m_Floor );
	DrawPhysicsWorld( m_Draw, m_World, { .bColliders = true } );
	EXPECT_EQ( m_Draw.GetLines( false ).size(), kBoxLines );
}

TEST_F( PhysicsDrawTests, AColliderIsWhereItsEntityIsDrawn )
{
	m_World.RemoveCollider( &m_Floor );
	m_Body.SetLinearVelocity( Vec3( 60.0f, 0.0f, 0.0f ) );
	m_World.Update( m_World.GetStepTime() * 1.5f );
	DrawCollider( m_Draw, m_Box );

	const float drawn = m_Body.GetInterpolatedPose().position.x;
	EXPECT_LT( drawn, m_Body.GetCentroid().x - 0.1f );
	EXPECT_NEAR( GetOverlayBounds().GetCenter().x, drawn, 1e-4f );
}

TEST_F( PhysicsDrawTests, TheColorSaysHowItMoves )
{
	const Color dynamic = GetColor();
	m_Body.SetType( BodyType::Kinematic );
	const Color kinematic = GetColor();
	m_Body.SetType( BodyType::Static );
	const Color isStatic = GetColor();
	EXPECT_TRUE( dynamic != kinematic && dynamic != isStatic && kinematic != isStatic );

	m_Box.SetBody( nullptr );
	EXPECT_TRUE( GetColor() == isStatic );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	m_Box.SetCollisionFlags( flags );
	const Color detector = GetColor();
	EXPECT_TRUE( detector != dynamic && detector != kinematic && detector != isStatic );
}

TEST_F( PhysicsDrawTests, AMeshIsItsTrianglesUnlessThereAreTooMany )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	MeshCollider         collider;
	DrawCollider( m_Draw, collider, pose, Color::V_White );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	collider.SetMesh( MakeGrid( 1 ) );
	DrawCollider( m_Draw, collider, pose, Color::V_White );
	ASSERT_EQ( m_Draw.GetLines( true ).size(), 6u );
	for( const EditorDebugDraw::Line& line : m_Draw.GetLines( true ) )
	{
		const Vec3 local = TransformPoint( Inverse( pose ), line.from );
		EXPECT_NEAR( local.y, 0.0f, 1e-5f );
		EXPECT_TRUE( local.x > -1e-5f && local.x < 1.0f + 1e-5f && local.z > -1e-5f && local.z < 1.0f + 1e-5f );
	}

	m_Draw.Clear();
	collider.SetMesh( MakeGrid( 110 ) );
	DrawCollider( m_Draw, collider, pose, Color::V_White );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), kBoxLines );
}

TEST_F( PhysicsDrawTests, AHullIsItsEdgesOnce )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	HullCollider         collider;
	DrawCollider( m_Draw, collider, pose, Color::V_White );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	std::vector<Vec3> corners( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ), corners.data() );
	collider.SetHull( new_shared<CollisionHull>( ConvexHull( corners ) ) );
	DrawCollider( m_Draw, collider, pose, Color::V_White );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), kBoxLines );

	collider.SetPose( pose );
	const BoundingBox bounds = collider.GetBounds();
	for( const EditorDebugDraw::Line& line : m_Draw.GetLines( true ) )
	{
		EXPECT_LT( bounds.GetCenter().Distance( line.from ), 3.75f );
		EXPECT_GT( bounds.GetCenter().Distance( line.from ), 3.73f );
	}
}

TEST_F( PhysicsDrawTests, ACompoundIsItsShapesWithAColorEach )
{
	CompoundCollider compound;
	compound.AddShape( new_unique<BoxCollider>(), RigidTransform( Vec3( 3.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	compound.AddShape( new_unique<BoxCollider>(), RigidTransform( Vec3( -3.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	compound.SetShapeFlags( 1, flags );

	compound.SetPose( RigidTransform( Vec3( 0.0f, 0.0f, 5.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	compound.PlaceShapes();
	DrawCollider( m_Draw, compound );
	const std::vector<EditorDebugDraw::Line>& lines = m_Draw.GetLines( false );
	ASSERT_EQ( lines.size(), 2 * kBoxLines );
	for( u32 i = 0; i < 2; ++i )
	{
		BoundingBox drawn;
		for( u64 j = 0; j < kBoxLines; ++j )
		{
			const EditorDebugDraw::Line& line = lines[i * kBoxLines + j];
			EXPECT_TRUE( line.color == lines[i * kBoxLines].color );
			drawn.Add( line.from );
			drawn.Add( line.to );
		}
		EXPECT_LT( drawn.min.Distance( compound.GetShape( i ).GetBounds().min ), 1e-4f );
		EXPECT_LT( drawn.max.Distance( compound.GetShape( i ).GetBounds().max ), 1e-4f );
	}
	EXPECT_TRUE( lines[0].color != lines[kBoxLines].color );

	DrawCollider( m_Draw, compound, RigidTransform::V_Identity, Color::V_White );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), 2 * kBoxLines );
}

TEST_F( PhysicsDrawTests, AContactHasAnArrowAlongItsNormal )
{
	m_Body.Place( RigidTransform( Vec3( 0.0f, -0.01f, 0.0f ), Quat::V_Identity ) );
	m_World.Update( m_World.GetStepTime() );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	DrawPhysicsWorld( m_Draw, m_World, { .bContacts = true } );

	// Note: From between the two boxes, up towards the second one
	const BoundingBox bounds = GetOverlayBounds();
	EXPECT_NEAR( bounds.max.y, 0.0f, 0.02f );
	EXPECT_GT( bounds.min.y, -0.6f );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );
}

TEST_F( PhysicsDrawTests, AnIslandIsABoxAroundItsBodies )
{
	m_Body.Place( RigidTransform( Vec3( 0.0f, -0.01f, 0.0f ), Quat::V_Identity ) );
	m_World.Update( m_World.GetStepTime() );
	DrawPhysicsWorld( m_Draw, m_World, { .bIslands = true } );
	const std::vector<EditorDebugDraw::Line>& lines = m_Draw.GetLines( true );
	ASSERT_EQ( lines.size(), kBoxLines );
	EXPECT_TRUE( lines[0].color == Color::V_Yellow );
}

TEST_F( PhysicsDrawTests, ATreeIsTheBoxOfEachNodeWithParentsFainter )
{
	BoxCollider others[3];
	for( int i = 0; i < 3; ++i )
	{
		others[i].SetPose( RigidTransform( Vec3( static_cast<float>( i ) * 3.0f, 5.0f, 0.0f ), Quat::V_Identity ) );
		m_World.AddCollider( &others[i] );
	}
	DrawPhysicsWorld( m_Draw, m_World, { .bTrees = true } );

	// Note: Four static ones with three parents, and the one that moves
	const std::vector<EditorDebugDraw::Line>& lines = m_Draw.GetLines( true );
	EXPECT_EQ( lines.size(), 8 * kBoxLines );
	EXPECT_EQ( std::count_if( lines.begin(), lines.end(), []( const EditorDebugDraw::Line& line ) { return line.color.a < 1.0f; } ), 3 * static_cast<int>( kBoxLines ) );
	for( Collider& other : others )
	{
		m_World.RemoveCollider( &other );
	}

	m_Draw.Clear();
	DrawTree( m_Draw, PhysicsWorld().GetMovingTree(), Color::V_White );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );
}

TEST_F( PhysicsDrawTests, DrawsJointsOnlyWhenAsked )
{
	BallJoint joint( nullptr, &m_Body, RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat::V_Identity ) );
	m_World.AddJoint( &joint );
	PhysicsDrawSettings settings;
	DrawPhysicsWorld( m_Draw, m_World, settings );
	EXPECT_TRUE( m_Draw.GetLines( false ).empty() );

	settings.bJoints = true;
	DrawPhysicsWorld( m_Draw, m_World, settings );
	const u64 plainLines = m_Draw.GetLines( false ).size();
	EXPECT_GT( GetOverlayBounds().max.y, 1.99f );

	m_Draw.Clear();
	joint.SetCone( 0.5f );
	joint.SetTwist( -0.5f, 0.5f );
	DrawPhysicsWorld( m_Draw, m_World, settings );
	EXPECT_GT( m_Draw.GetLines( false ).size(), plainLines );
	m_World.RemoveJoint( &joint );
}

TEST_F( PhysicsDrawTests, AJointGoesToTheCenterOfMass )
{
	// Note: Its box is far from where its pose is, like the parts of a ragdoll
	const Vec3       center( 0.0f, 10.0f, 0.0f );
	CompoundCollider compound;
	compound.AddShape( new_unique<BoxCollider>( Vec3::V_One ), RigidTransform( center, Quat::V_Identity ) );
	m_Body.SetMassProperties( 1.0f, compound.GetMassProperties() );

	const BallJoint joint( nullptr, &m_Body, RigidTransform( center, Quat::V_Identity ) );
	DrawJoint( m_Draw, joint );
	EXPECT_GT( GetOverlayBounds().min.y, 9.0f );
}

TEST_F( PhysicsDrawTests, DrawsTheRangeOfAHinge )
{
	HingeJoint joint( nullptr, &m_Body, RigidTransform::V_Identity );
	DrawJoint( m_Draw, joint );
	const u64 plainLines = m_Draw.GetLines( false ).size();

	m_Draw.Clear();
	joint.SetRange( -0.5f, 0.5f );
	DrawJoint( m_Draw, joint );
	EXPECT_GT( m_Draw.GetLines( false ).size(), plainLines );
}

TEST_F( PhysicsDrawTests, DrawsASpringFromEndToEnd )
{
	const SpringJoint joint( nullptr, &m_Body, Vec3( 0.0f, 5.0f, 0.0f ), Vec3( 0.0f, -5.0f, 0.0f ) );
	DrawJoint( m_Draw, joint );
	EXPECT_NEAR( GetOverlayBounds().max.y, 5.0f, 0.1f );
	EXPECT_NEAR( GetOverlayBounds().min.y, -5.0f, 0.1f );
}
