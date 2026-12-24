#include "../physics/joints/jointTests.h"

#include <core/math/conversions.h>
#include <core/model/formats/objFile.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/shapes/collisionMesh.h>

// Note: The terrain that the labs share, with bodies that fall all over it
class TerrainTests : public JointTests
{
protected:
	static unique<Collider> MakeShape( int index )
	{
		if( index % 3 == 0 )
			return new_unique<SphereCollider>( 0.33f );
		if( index % 3 == 1 )
			return new_unique<BoxCollider>( Vec3( 0.38f, 0.27f, 0.33f ) );

		return new_unique<CapsuleCollider>( 0.25f, 0.25f );
	}
};

TEST_F( TerrainTests, TheBodiesStayOnIt )
{
	ModelDefinition definition;
	ModelDrawData   model;
	ASSERT_TRUE( ObjFile::Import( LABS_ASSETS_PATH "models/terrain.obj", definition, model ) );
	EXPECT_EQ( model.indices.size(), 8192u * 3 );

	const shared<CollisionMesh> mesh = new_shared<CollisionMesh>( model.positions, model.indices );
	AddObject( new_unique<MeshCollider>( mesh ), RigidTransform(), 1.0f, BodyType::Static );

	constexpr int kAcross = 6;
	for( int i = 0; i < kAcross * kAcross; ++i )
	{
		const float count = static_cast<float>( i );
		const Vec3  place( static_cast<float>( i % kAcross ) * 2.0f - 5.0f, 3.5f, static_cast<float>( i / kAcross ) * 2.0f - 5.0f );
		AddObject( MakeShape( i ), RigidTransform( place, GetQuatFromEuler( Vec3( count * 61.0f, count * 137.0f, count * 37.0f ) ) ) );
	}
	RunSeconds( 10.0f );

	const float edge = model.GetBoundingVolume().GetSize().x * 0.5f;
	for( u64 i = 1; i < m_Objects.size(); ++i )
	{
		const Vec3 center = m_Objects[i]->GetCentroid();
		EXPECT_LT( fabsf( center.x ), edge );
		EXPECT_LT( fabsf( center.z ), edge );

		// Note: The lowest valley is a bit under 0
		EXPECT_GT( center.y, -0.1f );
		EXPECT_LT( m_Objects[i]->GetLinearVelocity().Length(), 3.0f );
	}
}
