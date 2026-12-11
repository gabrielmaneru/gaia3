#include <gtest/gtest.h>

#include <core/app.h>
#include <editor/levelEditor.h>
#include <gfx/renderer/renderer.h>
#include <math/shapes/axisAlignedBox.h>
#include <scene/componentFactory.h>
#include <scene/entity.h>
#include <scene/level.h>

namespace
{
// Note: A box around its entity's position, drawing nothing, that rays hit
class BoxRenderComponent : public Component, public Renderable
{
	RTTI_DECLARE_COMP( BoxRenderComponent, Component )
public:
	void OnAddComponent() override { Renderable::Register(); }
	void OnRemoveComponent() override { Renderable::Unregister(); }

	Matrix44 GetModelMatrix() const override { return Matrix44(); }
	void     Draw( const DrawContext&, const Drawable&, DrawPass ) const override {}

	BoundingBox GetWorldBoundingBox() const override
	{
		BoundingBox box;
		box.Add( GetOwner()->GetPosition() - halfSize );
		box.Add( GetOwner()->GetPosition() + halfSize );
		return box;
	}

	bool RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const override
	{
		outTriangle = 0;
		return ::Raycast( ray, AxisAlignedBox( GetWorldBoundingBox() ), outHit ) && outHit.distance <= maxDistance;
	}

	Vec3 halfSize = Vec3( Scalar( 0.5f ) );
};

Entity* AddBox( Level& level, const Vec3& position, const Vec3& halfSize )
{
	Entity* entity = level.CreateEntity( "Box" );
	entity->SetPosition( position );
	entity->AddComponent<BoxRenderComponent>()->halfSize = halfSize;
	return entity;
}

} // namespace

RTTI_DEFINE_COMP( BoxRenderComponent )

TEST( RendererRaycastTests, HitsTheNearestRenderable )
{
	Level         level;
	const Entity* near = AddBox( level, Vec3::V_Front * Scalar( 3.0f ), Vec3( Scalar( 0.5f ) ) );
	AddBox( level, Vec3::V_Front * Scalar( 6.0f ), Vec3( Scalar( 0.5f ) ) );
	App::GetRenderer().UpdateTree();

	SceneRayHit hit;
	ASSERT_TRUE( App::GetRenderer().RaycastWorld( Ray( Vec3::V_Zero, Vec3::V_Front ), 100.0f, hit ) );
	EXPECT_EQ( hit.renderable, near->GetComponent<BoxRenderComponent>() );
	EXPECT_NEAR( hit.hit.distance, 2.5f, 1e-4f );
}

TEST( RendererRaycastTests, MaxDistanceStopsShortOfIt )
{
	Level level;
	AddBox( level, Vec3::V_Front * Scalar( 3.0f ), Vec3( Scalar( 0.5f ) ) );
	App::GetRenderer().UpdateTree();

	SceneRayHit hit;
	EXPECT_FALSE( App::GetRenderer().RaycastWorld( Ray( Vec3::V_Zero, Vec3::V_Front ), 2.0f, hit ) );
	EXPECT_FALSE( App::GetRenderer().RaycastWorld( Ray( Vec3::V_Zero, Vec3::V_Back ), 100.0f, hit ) );
}

TEST( RendererRaycastTests, DropToSurfaceRestsItOnWhatIsBelow )
{
	Level   level;
	Entity* floor = AddBox( level, Vec3::V_Zero, Vec3( 5.0f, 0.5f, 5.0f ) );
	Entity* crate = AddBox( level, Vec3( 1.0f, 3.0f, -2.0f ), Vec3( Scalar( 0.5f ) ) );
	App::GetRenderer().UpdateTree();

	ASSERT_TRUE( LevelEditor::DropToSurface( *crate ) );
	EXPECT_NEAR( crate->GetPosition().y, 1.0f, 1e-3f );
	EXPECT_FLOAT_EQ( crate->GetPosition().x, 1.0f );
	EXPECT_FLOAT_EQ( crate->GetPosition().z, -2.0f );

	// Note: Nothing under the floor, it stays
	EXPECT_FALSE( LevelEditor::DropToSurface( *floor ) );
	EXPECT_EQ( floor->GetPosition(), Vec3::V_Zero );
}
