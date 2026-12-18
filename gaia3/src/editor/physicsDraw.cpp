#include "physicsDraw.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/matrixTransforms.h>
#include <math/spatial/bvh.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <vector>

namespace
{
const Color& GetColliderColor( const CollisionFlags& flags, const RigidBody* body )
{
	if( flags.resolve == 0 )
		return Color::V_Orange;

	if( body == nullptr || body->GetType() == BodyType::Static )
		return Color::V_SkyBlue;

	return body->GetType() == BodyType::Kinematic ? Color::V_Pink : Color::V_LightGreen;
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
	for( u32 i = 0; i < compound.GetPieceCount(); ++i )
	{
		const Collider& piece = compound.GetPiece( i );
		DrawCollider( draw, piece, pose * compound.GetPiecePose( i ), GetColliderColor( piece.GetCollisionFlags(), collider.GetBody() ), false );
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
		for( u32 i = 0; i < compound.GetPieceCount(); ++i )
		{
			DrawCollider( draw, compound.GetPiece( i ), pose * compound.GetPiecePose( i ), color, bDepthTest );
		}
		break;
	}
	case ColliderType::Triangle:
		break;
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
