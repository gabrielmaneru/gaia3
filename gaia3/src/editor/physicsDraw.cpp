#include "physicsDraw.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <math/spatial/bvh.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>
#include <physics/physicsActor.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <math.h>
#include <vector>

namespace
{
const Color& GetColliderColor( const CollisionFlags& flags, const RigidBody& body )
{
	if( flags.resolve == 0 )
		return Color::V_Orange;

	if( body.GetType() == BodyType::Static )
		return Color::V_SkyBlue;

	if( body.GetType() == BodyType::Kinematic )
		return Color::V_Pink;

	return body.IsAsleep() ? Color::V_Teal : Color::V_LightGreen;
}

void DrawMesh( EditorDebugDraw& draw, const CollisionMesh& mesh, const RigidTransform& pose, const Color& color, bool bDepthTest )
{
	constexpr u32 kMaxTriangles = 20000;
	if( mesh.GetTriangleCount() > kMaxTriangles )
	{
		draw.AddBox( mesh.GetBounds(), GetMatrix44FromScaledTransform( ScaledTransform( pose.position, pose.rotation, Vec3::V_One ) ), color, bDepthTest );
		return;
	}

	for( u32 i = 0; i < mesh.GetTriangleCount(); ++i )
	{
		const Triangle triangle = mesh.GetTriangle( i );
		const Vec3     a        = TransformPoint( pose, triangle.a );
		const Vec3     b        = TransformPoint( pose, triangle.b );
		const Vec3     c        = TransformPoint( pose, triangle.c );
		draw.AddLine( a, b, color, bDepthTest );
		draw.AddLine( b, c, color, bDepthTest );
		draw.AddLine( c, a, color, bDepthTest );
	}
}

void DrawHull( EditorDebugDraw& draw, const ConvexHull& hull, const RigidTransform& pose, const Color& color, bool bDepthTest )
{
	// Note: Each edge once, from one of its two half-edges
	const HalfEdgeMesh& mesh = hull.GetMesh();
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		if( i < mesh.GetHalfEdge( i ).twin )
		{
			const Vec3 from = TransformPoint( pose, mesh.GetCorner( mesh.GetHalfEdge( i ).corner ) );
			draw.AddLine( from, TransformPoint( pose, mesh.GetCorner( mesh.GetEndCorner( i ) ) ), color, bDepthTest );
		}
	}
}

Vec3 GetDrawnCentroid( const RigidBody& body )
{
	const PhysicsActor& actor = *body.GetActor();
	return TransformPoint( actor.GetInterpolatedBodyPose( body.GetIndex() ) * Inverse( body.GetLocalPose() ), body.GetLocalCentroid() );
}

// Note: Where the center of a body and its end of a joint are drawn
RigidTransform GetDrawnPlace( const RigidBody* body, const RigidTransform& frame )
{
	return body != nullptr ? body->GetActor()->GetInterpolatedBodyPose( body->GetIndex() ) * frame : frame;
}

void DrawCone( EditorDebugDraw& draw, const RigidTransform& place, float angle, float length, const Color& color )
{
	constexpr int kSides     = 24;
	constexpr int kSideLines = 4;
	const auto    getRimFn   = [&]( int side ) {
		const float around = 2.0f * kPi * static_cast<float>( side ) / static_cast<float>( kSides );
		return TransformPoint( place, Vec3( sinf( angle ) * cosf( around ), cosf( angle ), sinf( angle ) * sinf( around ) ) * Scalar( length ) );
	};
	for( int i = 0; i < kSides; ++i )
	{
		draw.AddLine( getRimFn( i ), getRimFn( i + 1 ), color, false );
		if( i % ( kSides / kSideLines ) == 0 )
		{
			draw.AddLine( place.position, getRimFn( i ), color, false );
		}
	}
}

// Note: Around an axis of the second's frame, with pointer for how it is turned now. A whole turn has no ends
void DrawRange( EditorDebugDraw& draw, const RigidTransform& second, const Vec3& axis, const Vec3& pointer, float angle, float lowest, float highest )
{
	if( highest - lowest >= 2.0f * kPi )
		return;

	const auto getEndFn = [&]( float end ) { return TransformPoint( second, GetQuatFromRotationVector( axis * Scalar( end - angle ) ).Rotate( pointer ) ); };
	draw.AddLine( second.position, getEndFn( lowest ), Color::V_Pink, false );
	draw.AddLine( second.position, getEndFn( highest ), Color::V_Pink, false );
	draw.AddLine( second.position, getEndFn( angle ), Color::V_Yellow, false );
}

void DrawHingeLimits( EditorDebugDraw& draw, const HingeJoint& joint, const RigidTransform& first, const RigidTransform& second )
{
	constexpr float kAxisLength  = 0.1f;
	constexpr float kRangeLength = 0.2f;

	const Vec3 along = Vec3::V_Right * Scalar( kAxisLength );
	draw.AddLine( TransformPoint( first, -along ), TransformPoint( first, along ), Color::V_Cyan, false );
	DrawRange( draw, second, Vec3::V_Right, Vec3::V_Down * Scalar( kRangeLength ), joint.GetAngle(), joint.GetLowestAngle(), joint.GetHighestAngle() );
}

void DrawBallLimits( EditorDebugDraw& draw, const BallJoint& joint, const RigidTransform& first, const RigidTransform& second )
{
	constexpr float kConeLength  = 0.25f;
	constexpr float kTwistLength = 0.15f;

	// Note: Below the joint, as a limb hangs from it
	const Vec3 down = Vec3::V_Down;
	if( joint.GetCone() < kPi )
	{
		const RigidTransform flipped( first.position, first.rotation * GetQuatFromEuler( Vec3( 180.0f, 0.0f, 0.0f ) ) );
		DrawCone( draw, flipped, joint.GetCone(), kConeLength, Color::V_Cyan );
		draw.AddLine( second.position, TransformPoint( second, down * Scalar( kConeLength ) ), Color::V_Yellow, false );
	}
	DrawRange( draw, second, Vec3::V_Up, Vec3::V_Right * Scalar( kTwistLength ), joint.GetTwist(), joint.GetLowestTwist(), joint.GetHighestTwist() );
}

void DrawSpring( EditorDebugDraw& draw, const Vec3& from, const Vec3& to )
{
	constexpr int   kTurns  = 8;
	constexpr int   kPoints = kTurns * 12;
	constexpr float kRadius = 0.06f;

	Vec3 right;
	Vec3 back;
	GetPerpendicularAxes( NormalizeSafe( to - from, Vec3::V_Up ), right, back );
	Vec3 last = from;
	for( int i = 1; i <= kPoints; ++i )
	{
		// Note: Starts and ends at the points themselves
		const float along  = static_cast<float>( i ) / static_cast<float>( kPoints );
		const float around = along * static_cast<float>( kTurns ) * 2.0f * kPi;
		const float radius = i < kPoints ? kRadius : 0.0f;
		const Vec3  point  = Lerp( from, to, along ) + ( right * Scalar( cosf( around ) ) + back * Scalar( sinf( around ) ) ) * Scalar( radius );
		draw.AddLine( last, point, Color::V_Cyan, false );
		last = point;
	}
}

// Note: Not a compound
void DrawShape( EditorDebugDraw& draw, const Collider& collider, const RigidTransform& pose, const Color& color, bool bDepthTest )
{
	switch( collider.GetType() )
	{
	case ColliderType::Sphere:
		draw.AddSphere( static_cast<const SphereCollider&>( collider ).GetSphere().Transformed( pose ), pose.rotation, color, bDepthTest );
		break;
	case ColliderType::Box:
		draw.AddOrientedBox( static_cast<const BoxCollider&>( collider ).GetBox().Transformed( pose ), color, bDepthTest );
		break;
	case ColliderType::Capsule:
		draw.AddCapsule( static_cast<const CapsuleCollider&>( collider ).GetCapsule().Transformed( pose ), pose.rotation, color, bDepthTest );
		break;
	case ColliderType::Mesh:
		if( const CollisionMesh* mesh = static_cast<const MeshCollider&>( collider ).GetMesh() )
		{
			DrawMesh( draw, *mesh, pose, color, bDepthTest );
		}
		break;
	case ColliderType::Hull:
		if( const CollisionHull* hull = static_cast<const HullCollider&>( collider ).GetHull() )
		{
			DrawHull( draw, hull->GetHull(), pose, color, bDepthTest );
		}
		break;
	case ColliderType::Cylinder:
		draw.AddCylinder( static_cast<const CylinderCollider&>( collider ).GetCylinder().Transformed( pose ), pose.rotation, color, bDepthTest );
		break;
	case ColliderType::Compound:
	case ColliderType::Triangle:
		break;
	}
}
} // namespace

void DrawPhysicsWorld( EditorDebugDraw& draw, const PhysicsWorld& world, const PhysicsDrawSettings& settings )
{
	if( settings.bTrees )
	{
		DrawTree( draw, world.GetStaticTree(), Color::V_Gray );
		DrawTree( draw, world.GetMovingTree(), Color::V_Cyan );
	}
	if( settings.bColliders )
	{
		for( const unique<PhysicsActor>& actor : world.GetActors() )
		{
			DrawCollider( draw, *actor );
		}
	}
	if( settings.bContacts )
	{
		for( const Contact& contact : world.GetContacts() )
		{
			DrawContacts( draw, contact.manifold.Transformed( contact.first->GetActor()->GetInterpolatedBodyPose( contact.first->GetIndex() ) ) );
		}
	}
	if( settings.bIslands )
	{
		DrawIslands( draw, world );
	}
	if( settings.bJoints )
	{
		for( const Joint* joint : world.GetJoints() )
		{
			DrawJoint( draw, *joint );
		}
	}
}

void DrawCollider( EditorDebugDraw& draw, const PhysicsActor& actor )
{
	for( u32 i = 0; i < actor.GetShapeCount(); ++i )
	{
		const Collider&  shape = actor.GetCollider().GetShape( i );
		const RigidBody& body  = actor.GetBodyOfShape( i );
		DrawShape( draw, shape, actor.GetInterpolatedBodyPose( body.GetIndex() ) * actor.GetShapePose( i ), GetColliderColor( shape.GetCollisionFlags(), body ), false );
	}
}

void DrawCollider( EditorDebugDraw& draw, const PhysicsActor& actor, const Color& color, bool bDepthTest )
{
	for( u32 i = 0; i < actor.GetShapeCount(); ++i )
	{
		DrawShape( draw, actor.GetCollider().GetShape( i ), actor.GetInterpolatedBodyPose( actor.GetBodyOfShape( i ).GetIndex() ) * actor.GetShapePose( i ), color, bDepthTest );
	}
}

void DrawCollider( EditorDebugDraw& draw, const Collider& collider, const RigidTransform& pose, const Color& color, bool bDepthTest )
{
	for( u32 i = 0; i < collider.GetShapeCount(); ++i )
	{
		DrawShape( draw, collider.GetShape( i ), pose * collider.GetShapePose( i ), color, bDepthTest );
	}
}

void DrawIslands( EditorDebugDraw& draw, const PhysicsWorld& world )
{
	for( const Island& island : world.GetIslands() )
	{
		BoundingBox bounds;
		for( const RigidBody* body : island.bodies )
		{
			const PhysicsActor& actor = *body->GetActor();
			if( body->GetIndex() == 0 && actor.HasCollider() )
			{
				bounds.Add( actor.GetCollider().GetBounds().Transformed( actor.GetBodyPose( 0 ) ) );
			}
		}
		if( !bounds.IsEmpty() )
		{
			draw.AddAxisAlignedBox( AxisAlignedBox( bounds ), island.bodies.front()->IsAsleep() ? Color::V_Gray : Color::V_Yellow );
		}
	}
}

void DrawContacts( EditorDebugDraw& draw, const ContactManifold& manifold )
{
	constexpr float kArrowLength = 0.5f;
	constexpr float kPointRadius = 0.03f;
	constexpr float kApartAlpha  = 0.3f;
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		const ContactPoint& point     = manifold.points[i];
		const Vec3          halfDepth = manifold.normal * Scalar( point.depth * 0.5f );
		const float         alpha     = point.depth >= 0.0f ? 1.0f : kApartAlpha;
		draw.AddRay( Ray( point.position + halfDepth, manifold.normal ), kArrowLength, Color::V_Yellow.WithAlpha( alpha ), false );
		draw.AddLine( point.position - halfDepth, point.position + halfDepth, Color::V_Red.WithAlpha( alpha ), false );
		draw.AddSphere( Sphere( point.position, kPointRadius ), Color::V_Yellow.WithAlpha( alpha ), false );
	}
}

void DrawJoint( EditorDebugDraw& draw, const Joint& joint )
{
	constexpr float kPointRadius = 0.04f;

	const RigidTransform first  = GetDrawnPlace( joint.GetFirst(), joint.GetFirstFrame() );
	const RigidTransform second = GetDrawnPlace( joint.GetSecond(), joint.GetSecondFrame() );
	draw.AddSphere( Sphere( first.position, kPointRadius ), Color::V_White, false );
	if( joint.GetType() == JointType::Spring )
	{
		DrawSpring( draw, first.position, second.position );
	}
	else
	{
		draw.AddLine( first.position, second.position, Color::V_Orange, false );
	}
	if( joint.GetFirst() != nullptr )
	{
		draw.AddLine( GetDrawnCentroid( *joint.GetFirst() ), first.position, Color::V_White, false );
	}
	if( joint.GetSecond() != nullptr )
	{
		draw.AddLine( GetDrawnCentroid( *joint.GetSecond() ), second.position, Color::V_White, false );
	}

	if( joint.GetType() == JointType::Ball )
	{
		DrawBallLimits( draw, static_cast<const BallJoint&>( joint ), first, second );
	}
	if( joint.GetType() == JointType::Hinge )
	{
		DrawHingeLimits( draw, static_cast<const HingeJoint&>( joint ), first, second );
	}
}

void DrawTree( EditorDebugDraw& draw, const Bvh& tree, const Color& color )
{
	constexpr float kParentAlpha = 0.3f;
	if( tree.GetRoot() == Bvh::kNoNode )
		return;

	std::vector<u32> stack = { tree.GetRoot() };
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		const bool bLeaf = tree.IsLeaf( node );
		draw.AddAxisAlignedBox( AxisAlignedBox( tree.GetNodeBounds( node ) ), bLeaf ? color : color.WithAlpha( kParentAlpha ) );
		if( !bLeaf )
		{
			stack.push_back( tree.GetChild( node, 0 ) );
			stack.push_back( tree.GetChild( node, 1 ) );
		}
	}
}
