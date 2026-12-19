#include "physicsDraw.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <math/spatial/bvh.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <map>
#include <math.h>
#include <vector>

namespace
{
const Color& GetColliderColor( const CollisionFlags& flags, const RigidBody* body )
{
	if( flags.resolve == 0 )
		return Color::V_Orange;

	if( body == nullptr || body->GetType() == BodyType::Static )
		return Color::V_SkyBlue;

	if( body->GetType() == BodyType::Kinematic )
		return Color::V_Pink;

	return body->IsAsleep() ? Color::V_Teal : Color::V_LightGreen;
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
	return TransformPoint( body.GetInterpolatedPose() * Inverse( body.GetPose() ), body.GetCentroid() );
}

// Note: Where the center of a body and its end of a joint are drawn
RigidTransform GetDrawnPlace( const RigidBody* body, const RigidTransform& frame )
{
	return body != nullptr ? body->GetInterpolatedPose() * frame : frame;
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
		for( const Collider* collider : world.GetColliders() )
		{
			DrawCollider( draw, *collider );
		}
	}
	if( settings.bContacts )
	{
		for( const Contact& contact : world.GetContacts() )
		{
			DrawContacts( draw, contact.manifold );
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

void DrawCollider( EditorDebugDraw& draw, const Collider& collider )
{
	const RigidTransform pose = collider.GetBody() != nullptr ? collider.GetBody()->GetInterpolatedPose() : collider.GetPose();
	if( collider.GetType() != ColliderType::Compound )
	{
		DrawCollider( draw, collider, pose, GetColliderColor( collider.GetCollisionFlags(), collider.GetBody() ), false );
		return;
	}

	const CompoundCollider& compound = static_cast<const CompoundCollider&>( collider );
	for( u32 i = 0; i < compound.GetShapeCount(); ++i )
	{
		const Collider& shape = compound.GetShape( i );
		DrawCollider( draw, shape, pose * compound.GetShapePose( i ), GetColliderColor( shape.GetCollisionFlags(), collider.GetBody() ), false );
	}
}

void DrawCollider( EditorDebugDraw& draw, const Collider& collider, const RigidTransform& pose, const Color& color, bool bDepthTest )
{
	switch( collider.GetType() )
	{
	case ColliderType::Sphere:
		draw.AddSphere( static_cast<const SphereCollider&>( collider ).GetSphere( pose ), pose.rotation, color, bDepthTest );
		break;
	case ColliderType::Box:
		draw.AddOrientedBox( static_cast<const BoxCollider&>( collider ).GetBox( pose ), color, bDepthTest );
		break;
	case ColliderType::Capsule:
		draw.AddCapsule( static_cast<const CapsuleCollider&>( collider ).GetCapsule( pose ), pose.rotation, color, bDepthTest );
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
		draw.AddCylinder( static_cast<const CylinderCollider&>( collider ).GetCylinder( pose ), pose.rotation, color, bDepthTest );
		break;
	case ColliderType::Compound: {
		const CompoundCollider& compound = static_cast<const CompoundCollider&>( collider );
		for( u32 i = 0; i < compound.GetShapeCount(); ++i )
		{
			DrawCollider( draw, compound.GetShape( i ), pose * compound.GetShapePose( i ), color, bDepthTest );
		}
		break;
	}
	case ColliderType::Triangle:
		break;
	}
}

void DrawIslands( EditorDebugDraw& draw, const PhysicsWorld& world )
{
	std::map<const RigidBody*, BoundingBox> bodyBounds;
	for( const Collider* collider : world.GetColliders() )
	{
		if( collider->GetBody() != nullptr )
		{
			bodyBounds[collider->GetBody()].Add( collider->GetBounds() );
		}
	}

	for( const Island& island : world.GetIslands() )
	{
		BoundingBox bounds;
		for( const RigidBody* body : island.bodies )
		{
			const auto found = bodyBounds.find( body );
			if( found != bodyBounds.end() )
			{
				bounds.Add( found->second );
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
	if( dynamic_cast<const SpringJoint*>( &joint ) != nullptr )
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

	if( const BallJoint* ball = dynamic_cast<const BallJoint*>( &joint ) )
	{
		DrawBallLimits( draw, *ball, first, second );
	}
	if( const HingeJoint* hinge = dynamic_cast<const HingeJoint*>( &joint ) )
	{
		DrawHingeLimits( draw, *hinge, first, second );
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
