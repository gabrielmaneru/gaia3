#include "testActors.h"
#include "testAsserts.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/rigidBody.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <math.h>

namespace
{
constexpr u64 kBoxLines = 12;

// A box that falls on another one that never moves
class PhysicsDebugDrawTests : public testing::Test
{
protected:
	PhysicsDebugDrawTests() { debugDraw::SetTarget( &m_Draw ); }
	~PhysicsDebugDrawTests() override { debugDraw::SetTarget( nullptr ); }

	// Note: The bounds of the lines that are drawn over everything, like colliders and contacts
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
		m_Box.Editor_DebugDraw();
		return m_Draw.GetLines( false ).front().color;
	}

	PhysicsWorld    m_World;
	PhysicsActor&   m_Floor = AddActor( m_World, new_unique<BoxCollider>(), RigidTransform( Vec3( 0.0f, -1.0f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	PhysicsActor&   m_Box   = AddActor( m_World, new_unique<BoxCollider>() );
	PhysicsActor&   m_Body  = m_Box;
	EditorDebugDraw m_Draw;
};

// Note: A grid of side by side squares, with two triangles each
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

TEST_F( PhysicsDebugDrawTests, ShowsOnlyWhatIsAskedFor )
{
	m_World.Update( m_World.GetStepTime() );
	m_World.Editor_DebugDraw( {} );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() && m_Draw.GetLines( false ).empty() );

	m_World.Editor_DebugDraw( { .bColliders = true } );
	EXPECT_EQ( m_Draw.GetLines( false ).size(), 2 * kBoxLines );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	m_Draw.Clear();
	m_World.DestroyActor( &m_Floor );
	m_World.Editor_DebugDraw( { .bColliders = true } );
	EXPECT_EQ( m_Draw.GetLines( false ).size(), kBoxLines );
}

TEST_F( PhysicsDebugDrawTests, AColliderIsWhereItsEntityIsDrawn )
{
	m_World.DestroyActor( &m_Floor );
	m_Body.SetLinearVelocity( Vec3( 60.0f, 0.0f, 0.0f ) );
	m_World.Update( m_World.GetStepTime() * 1.5f );
	m_Box.Editor_DebugDraw();

	const float drawn = m_Body.GetInterpolatedPose().position.x;
	EXPECT_LT( drawn, m_Body.GetCentroid().x - 0.1f );
	EXPECT_NEAR( GetOverlayBounds().GetCenter().x, drawn, 1e-4f );
}

TEST_F( PhysicsDebugDrawTests, TheColorSaysHowItMoves )
{
	const Color dynamic = GetColor();
	m_Body.SetBodyType( BodyType::Kinematic );
	const Color kinematic = GetColor();
	m_Body.SetBodyType( BodyType::Static );
	const Color isStatic = GetColor();
	EXPECT_TRUE( dynamic != kinematic && dynamic != isStatic && kinematic != isStatic );

	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	m_Box.SetCollisionFlags( flags );
	const Color detector = GetColor();
	EXPECT_TRUE( detector != dynamic && detector != kinematic && detector != isStatic );
}

TEST_F( PhysicsDebugDrawTests, AMeshIsItsTrianglesUnlessThereAreTooMany )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	MeshCollider         collider;
	collider.Editor_DebugDraw( pose, Color::V_White, true );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	collider.SetMesh( MakeGrid( 1 ) );
	collider.Editor_DebugDraw( pose, Color::V_White, true );
	ASSERT_EQ( m_Draw.GetLines( true ).size(), 6u );
	for( const EditorDebugDraw::Line& line : m_Draw.GetLines( true ) )
	{
		const Vec3 local = TransformPoint( Inverse( pose ), line.from );
		EXPECT_NEAR( local.y, 0.0f, 1e-5f );
		EXPECT_TRUE( local.x > -1e-5f && local.x < 1.0f + 1e-5f && local.z > -1e-5f && local.z < 1.0f + 1e-5f );
	}

	m_Draw.Clear();
	collider.SetMesh( MakeGrid( 110 ) );
	collider.Editor_DebugDraw( pose, Color::V_White, true );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), kBoxLines );
}

TEST_F( PhysicsDebugDrawTests, AHullIsItsEdgesOnce )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	HullCollider         collider;
	collider.Editor_DebugDraw( pose, Color::V_White, true );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );

	std::vector<Vec3> corners( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ), corners.data() );
	collider.SetHull( new_shared<CollisionHull>( ConvexHull( corners ) ) );
	collider.Editor_DebugDraw( pose, Color::V_White, true );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), kBoxLines );

	const BoundingBox bounds = collider.GetBounds().Transformed( pose );
	for( const EditorDebugDraw::Line& line : m_Draw.GetLines( true ) )
	{
		EXPECT_LT( bounds.GetCenter().Distance( line.from ), 3.75f );
		EXPECT_GT( bounds.GetCenter().Distance( line.from ), 3.73f );
	}
}

TEST_F( PhysicsDebugDrawTests, ASolidColliderIsItsTriangles )
{
	constexpr u64 kBoxTriangles = 12;

	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	std::vector<Vec3>    corners( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ), corners.data() );
	HullCollider hull;
	hull.SetHull( new_shared<CollisionHull>( ConvexHull( corners ) ) );
	hull.Editor_DebugDraw( pose, Color::V_White, true, true );
	ASSERT_EQ( m_Draw.GetTriangles( true ).size(), kBoxTriangles );
	for( const EditorDebugDraw::Triangle& triangle : m_Draw.GetTriangles( true ) )
	{
		EXPECT_NEAR( pose.position.Distance( triangle.a ), sqrtf( 14.0f ), 1e-4f );
		EXPECT_GT( Cross( triangle.b - triangle.a, triangle.c - triangle.a ).Dot( triangle.a - pose.position ), 0.0f );
	}

	m_Draw.Clear();
	MeshCollider mesh;
	mesh.SetMesh( MakeGrid( 1 ) );
	mesh.Editor_DebugDraw( pose, Color::V_White, true, true );
	EXPECT_EQ( m_Draw.GetTriangles( true ).size(), 2u );

	m_Draw.Clear();
	CompoundCollider compound;
	compound.AddShape( new_unique<BoxCollider>(), pose );
	compound.AddShape( new_unique<BoxCollider>(), RigidTransform::V_Identity );
	compound.Editor_DebugDraw( pose, Color::V_White, true, true );
	EXPECT_EQ( m_Draw.GetTriangles( true ).size(), 2 * kBoxTriangles );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );
}

TEST_F( PhysicsDebugDrawTests, ACompoundIsItsShapesWithAColorEach )
{
	unique<CompoundCollider> shapes = new_unique<CompoundCollider>();
	shapes->AddShape( new_unique<BoxCollider>(), RigidTransform( Vec3( 3.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	shapes->AddShape( new_unique<BoxCollider>(), RigidTransform( Vec3( -3.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	shapes->SetShapeFlags( 1, flags );
	PhysicsActor&   actor    = AddActor( m_World, std::move( shapes ) );
	const Collider& compound = actor.GetCollider();

	actor.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, 0.0f, 5.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	actor.Editor_DebugDraw();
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
		const BoundingBox bounds = compound.GetShape( i ).GetBounds().Transformed( compound.FindShapePose( actor.GetPose(), i ) );
		EXPECT_LT( drawn.min.Distance( bounds.min ), 1e-4f );
		EXPECT_LT( drawn.max.Distance( bounds.max ), 1e-4f );
	}
	EXPECT_TRUE( lines[0].color != lines[kBoxLines].color );

	compound.Editor_DebugDraw( RigidTransform::V_Identity, Color::V_White, true );
	EXPECT_EQ( m_Draw.GetLines( true ).size(), 2 * kBoxLines );
}

TEST_F( PhysicsDebugDrawTests, AContactHasAnArrowAlongItsNormal )
{
	m_Body.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, -0.01f, 0.0f ), Quat::V_Identity ) );
	m_World.Update( m_World.GetStepTime() );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	m_World.Editor_DebugDraw( { .bContacts = true } );

	// Note: From between the two boxes, up toward the second one
	const BoundingBox bounds = GetOverlayBounds();
	EXPECT_NEAR( bounds.max.y, 0.0f, 0.02f );
	EXPECT_GT( bounds.min.y, -0.6f );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );
}

TEST_F( PhysicsDebugDrawTests, AnIslandIsABoxAroundItsBodies )
{
	m_Body.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, -0.01f, 0.0f ), Quat::V_Identity ) );
	m_World.Update( m_World.GetStepTime() );
	m_World.Editor_DebugDraw( { .bIslands = true } );
	const std::vector<EditorDebugDraw::Line>& lines = m_Draw.GetLines( true );
	ASSERT_EQ( lines.size(), kBoxLines );
	EXPECT_TRUE( lines[0].color == Color::V_Yellow );
}

TEST_F( PhysicsDebugDrawTests, ATreeIsTheBoxOfEachNodeWithParentsFainter )
{
	for( int i = 0; i < 3; ++i )
	{
		AddActor( m_World, new_unique<BoxCollider>(), RigidTransform( Vec3( static_cast<float>( i ) * 3.0f, 5.0f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	}
	m_World.Editor_DebugDraw( { .bTrees = true } );

	// Note: The four static boxes have three parents in their tree, and the box that moves is in another tree
	const std::vector<EditorDebugDraw::Line>& lines = m_Draw.GetLines( true );
	EXPECT_EQ( lines.size(), 8 * kBoxLines );
	EXPECT_EQ( std::count_if( lines.begin(), lines.end(), []( const EditorDebugDraw::Line& line ) { return line.color.a < 1.0f; } ), 3 * static_cast<int>( kBoxLines ) );

	m_Draw.Clear();
	PhysicsWorld().Editor_DebugDraw( { .bTrees = true } );
	EXPECT_TRUE( m_Draw.GetLines( true ).empty() );
}

TEST_F( PhysicsDebugDrawTests, DrawsJointsOnlyWhenAsked )
{
	BallJoint&          joint = m_Box.AddJoint( MakeJointAt<BallJoint>( nullptr, &m_Body, RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat::V_Identity ) ) );
	PhysicsDrawSettings settings;
	m_World.Editor_DebugDraw( settings );
	EXPECT_TRUE( m_Draw.GetLines( false ).empty() );

	settings.bJoints = true;
	m_World.Editor_DebugDraw( settings );
	const u64 plainLines = m_Draw.GetLines( false ).size();
	EXPECT_GT( GetOverlayBounds().max.y, 1.99f );

	m_Draw.Clear();
	joint.SetCone( 0.5f );
	joint.SetTwist( -0.5f, 0.5f );
	m_World.Editor_DebugDraw( settings );
	EXPECT_GT( m_Draw.GetLines( false ).size(), plainLines );
}

TEST_F( PhysicsDebugDrawTests, AJointGoesToTheCenterOfMass )
{
	// Note: The shape is far from the pose of its actor, like the parts of a ragdoll
	const Vec3       center( 0.0f, 10.0f, 0.0f );
	CompoundCollider compound;
	compound.AddShape( new_unique<BoxCollider>( Vec3::V_One ), RigidTransform( center, Quat::V_Identity ) );
	SetMassProperties( m_Body, 1.0f, compound.GetMassProperties() );

	const BallJoint joint( nullptr, 0, &m_Box, 0, RigidTransform( center, Quat::V_Identity ) );
	joint.Editor_DebugDraw();
	EXPECT_GT( GetOverlayBounds().min.y, 9.0f );
}

TEST_F( PhysicsDebugDrawTests, DrawsTheRangeOfAHinge )
{
	HingeJoint joint( nullptr, 0, &m_Box, 0, RigidTransform::V_Identity );
	joint.Editor_DebugDraw();
	const u64 plainLines = m_Draw.GetLines( false ).size();

	m_Draw.Clear();
	joint.SetRange( -0.5f, 0.5f );
	joint.Editor_DebugDraw();
	EXPECT_GT( m_Draw.GetLines( false ).size(), plainLines );
}

TEST_F( PhysicsDebugDrawTests, DrawsASpringFromEndToEnd )
{
	const SpringJoint joint( nullptr, 0, &m_Box, 0, Vec3( 0.0f, 5.0f, 0.0f ), Vec3( 0.0f, -5.0f, 0.0f ) );
	joint.Editor_DebugDraw();
	EXPECT_NEAR( GetOverlayBounds().max.y, 5.0f, 0.1f );
	EXPECT_NEAR( GetOverlayBounds().min.y, -5.0f, 0.1f );
}
