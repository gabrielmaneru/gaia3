#include "labColliders.h"

#include "labShapes.h"

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/utils/color.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <cfloat>
#include <iterator>
#include <string>

namespace
{
// Note: Makes the models about as large as the other colliders
constexpr float kModelSize = 1.4f;

const std::vector<ColliderShape>& GetLabShapes( LabModel model )
{
	constexpr const char* kFiles[] = { "", "teapot", "suzanne", "bunny", "dragon" };
	static ColliderData   files[std::size( kFiles )];

	ColliderData& data = files[static_cast<u32>( model )];
	if( data.IsEmpty() )
	{
		const std::string name = kFiles[static_cast<u32>( model )];
		ColliderAsset::ReadFile( LABS_ASSETS_PATH "props/" + name + "/" + name + "_hull.collider", data );
	}
	static const std::vector<ColliderShape> kNone;
	return data.IsEmpty() ? kNone : data.bodies[0].shapes;
}
} // namespace

unique<Collider> MakeLabCollider( ColliderType type, const Vec3& scale )
{
	const Vec3  positive = Max( scale, -scale );
	const float across   = Max( positive.x, positive.z );
	if( type == ColliderType::Sphere )
		return new_unique<SphereCollider>( 0.6f * Max( across, positive.y ) );
	if( type == ColliderType::Capsule )
		return new_unique<CapsuleCollider>( 0.35f * across, 0.6f * positive.y );
	if( type == ColliderType::Cylinder )
		return new_unique<CylinderCollider>( 0.45f * across, 0.6f * positive.y );

	return new_unique<BoxCollider>( Vec3( 0.7f, 0.5f, 0.6f ) * positive );
}

unique<HullCollider> MakeLabHull( LabModel model, const Vec3& scale )
{
	const std::vector<ColliderShape>& shapes = GetLabShapes( model );
	if( shapes.empty() )
		return new_unique<HullCollider>();

	// Note: Many models stand on their origin, and a gizmo in the middle is easier to use
	const ConvexHull& hull     = shapes[0].hull;
	const ConvexHull  centered = hull.Transformed( MakeTranslation( -CollisionHull( hull ).GetMass().centroid ) );

	const Vec3 size = hull.GetBounds().GetSize();
	return new_unique<HullCollider>( new_shared<CollisionHull>( centered, scale * Scalar( kModelSize / Max( size.x, Max( size.y, size.z ) ) ) ) );
}

void DrawLabCollider( const Collider& collider, const RigidTransform& pose, const Color& color )
{
	if( collider.GetType() != ColliderType::Mesh )
	{
		collider.Editor_DebugDraw( pose, color.WithAlpha( color.a * kLabFillAlpha ), true, true );
		collider.Editor_DebugDraw( pose, color, true );
	}
}

bool RaycastLabCollider( const Collider& collider, const RigidTransform& pose, const Ray& ray, RayHit& outHit )
{
	return collider.GetType() != ColliderType::Mesh && RaycastTransformed( collider, pose, ray, FLT_MAX, outHit );
}

void DrawLabContactsText( const std::vector<ContactManifold>& manifolds )
{
	if( manifolds.empty() )
	{
		ImGui::TextUnformatted( "Apart" );
	}

	for( const ContactManifold& manifold : manifolds )
	{
		ImGui::Text( "Normal %.3f %.3f %.3f", manifold.normal.x, manifold.normal.y, manifold.normal.z );
		for( u32 i = 0; i < manifold.pointCount; ++i )
		{
			// Note: The features without a number show -1
			const ContactFeature& feature = manifold.points[i].feature;
			ImGui::BulletText( "%.3f deep, features %d and %d", manifold.points[i].depth, static_cast<int>( feature.first ), static_cast<int>( feature.second ) );
		}
	}
}

bool EditLabColliderType( const char* label, ColliderType& type )
{
	const std::vector<ColliderType> types = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };

	int index = IndexOf( types, type );
	if( !ImGui::Combo( label, &index, "Sphere\0Box\0Capsule\0Cylinder\0" ) )
		return false;

	type = types[index];
	return true;
}
