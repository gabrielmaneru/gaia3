#include <gtest/gtest.h>

#include <core/gfx/renderer/renderer.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/frustum.h>

#include <algorithm>
#include <random>
#include <vector>

namespace
{
// Note: Is registered in the renderer while it exists, and draws nothing
class BoxRenderable : public Renderable
{
public:
	BoxRenderable( Renderer& renderer, const BoundingBox& bounds )
	    : m_Renderer( renderer ), m_Bounds( bounds )
	{
		m_Renderer.RegisterRenderable( *this );
	}

	~BoxRenderable() override { m_Renderer.UnregisterRenderable( *this ); }

	Matrix44    GetModelMatrix() const override { return Matrix44(); }
	void        Draw( const DrawContext&, const Drawable&, DrawPass ) const override {}
	BoundingBox GetWorldBoundingBox() const override { return m_Bounds; }

	void SetBounds( const BoundingBox& bounds ) { m_Bounds = bounds; }

private:
	Renderer&   m_Renderer;
	BoundingBox m_Bounds;
};

BoundingBox MakeBox( const Vec3& center, float halfSize )
{
	BoundingBox box;
	box.Add( center - Vec3( Scalar( halfSize ) ) );
	box.Add( center + Vec3( Scalar( halfSize ) ) );
	return box;
}

// Note: Looks down -Z from the origin, up to 10 units away
Frustum MakeView()
{
	return Frustum( MakePerspective( ToRadians( 60.0f ), 1.0f, 0.5f, 10.0f ) );
}

bool Holds( const std::vector<const Renderable*>& renderables, const Renderable* renderable )
{
	return std::find( renderables.begin(), renderables.end(), renderable ) != renderables.end();
}

class TestCamera : public RenderCamera
{
public:
	Matrix44 GetProjectionMatrix( rect ) const override { return Matrix44(); }
	Matrix44 GetViewMatrix() const override { return Matrix44(); }
};

class RendererCullingTests : public testing::Test
{
protected:
	std::vector<const Renderable*> GetVisible( const Frustum& frustum )
	{
		m_Renderer.UpdateTree();

		std::vector<const Renderable*> visible;
		u32                            culled = 0;
		m_Renderer.GatherVisible( frustum, visible, culled );
		EXPECT_EQ( visible.size() + culled, m_Renderer.GetRenderableCount() );
		return visible;
	}

	Renderer m_Renderer;
};
} // namespace

TEST_F( RendererCullingTests, KeepsWhatTheFrustumSeesAndLittleMore )
{
	std::mt19937                          random( 7 );
	std::uniform_real_distribution<float> position( -12.0f, 12.0f );
	std::vector<unique<BoxRenderable>>    boxes;
	for( int i = 0; i < 300; ++i )
	{
		boxes.push_back( new_unique<BoxRenderable>( m_Renderer, MakeBox( Vec3( position( random ), position( random ), position( random ) ), 0.3f ) ) );
	}

	const Frustum                        frustum = MakeView();
	const std::vector<const Renderable*> visible = GetVisible( frustum );
	EXPECT_LT( visible.size(), boxes.size() );
	for( const unique<BoxRenderable>& box : boxes )
	{
		const BoundingBox bounds = box->GetWorldBoundingBox();

		// Note: The boxes of the tree have a margin, so it can keep one that is just outside. It should never cull one that is inside
		BoundingBox fat = bounds;
		fat.Add( bounds.min - Vec3( Scalar( 0.2f ) ) );
		fat.Add( bounds.max + Vec3( Scalar( 0.2f ) ) );
		if( GetFrustumSide( frustum, AxisAlignedBox( bounds ) ) != FrustumSide::Outside )
		{
			EXPECT_TRUE( Holds( visible, box.get() ) );
		}
		else if( GetFrustumSide( frustum, AxisAlignedBox( fat ) ) == FrustumSide::Outside )
		{
			EXPECT_FALSE( Holds( visible, box.get() ) );
		}
	}
}

TEST_F( RendererCullingTests, AnEmptyBoxIsNeverCulled )
{
	const BoxRenderable unbounded( m_Renderer, BoundingBox{} );
	const BoxRenderable behind( m_Renderer, MakeBox( Vec3::V_Back * Scalar( 5.0f ), 0.5f ) );

	const std::vector<const Renderable*> visible = GetVisible( MakeView() );
	EXPECT_TRUE( Holds( visible, &unbounded ) );
	EXPECT_FALSE( Holds( visible, &behind ) );
}

TEST_F( RendererCullingTests, TurnedOffItKeepsEverything )
{
	const BoxRenderable behind( m_Renderer, MakeBox( Vec3::V_Back * Scalar( 5.0f ), 0.5f ) );

	m_Renderer.SetCullingEnabled( false );
	const std::vector<const Renderable*> visible = GetVisible( MakeView() );
	m_Renderer.SetCullingEnabled( true );

	EXPECT_TRUE( Holds( visible, &behind ) );
}

TEST_F( RendererCullingTests, ARenderableMovedOutOfViewIsCulled )
{
	BoxRenderable box( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	EXPECT_TRUE( Holds( GetVisible( MakeView() ), &box ) );

	box.SetBounds( MakeBox( Vec3::V_Back * Scalar( 5.0f ), 0.5f ) );
	EXPECT_FALSE( Holds( GetVisible( MakeView() ), &box ) );
}

TEST_F( RendererCullingTests, UnregisteringOneKeepsTheOthersRight )
{
	const Vec3          ahead = Vec3::V_Front * Scalar( 5.0f );
	const BoxRenderable first( m_Renderer, MakeBox( ahead, 0.5f ) );
	auto                middle = new_unique<BoxRenderable>( m_Renderer, MakeBox( ahead, 0.5f ) );
	const BoxRenderable last( m_Renderer, MakeBox( Vec3::V_Back * Scalar( 5.0f ), 0.5f ) );
	GetVisible( MakeView() );

	middle.reset();
	const std::vector<const Renderable*> visible = GetVisible( MakeView() );
	EXPECT_TRUE( Holds( visible, &first ) );
	EXPECT_FALSE( Holds( visible, &last ) );
}

TEST_F( RendererCullingTests, HandlesStayWhenOthersUnregister )
{
	const BoxRenderable first( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	auto                middle = new_unique<BoxRenderable>( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	const BoxRenderable last( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );

	const u32 firstHandle  = first.GetRenderHandle();
	const u32 middleHandle = middle->GetRenderHandle();
	const u32 lastHandle   = last.GetRenderHandle();
	middle.reset();

	EXPECT_EQ( first.GetRenderHandle(), firstHandle );
	EXPECT_EQ( last.GetRenderHandle(), lastHandle );
	EXPECT_EQ( m_Renderer.GetRenderable( lastHandle ), &last );
	EXPECT_EQ( m_Renderer.GetRenderable( middleHandle ), nullptr );

	// Note: The next one takes the free handle
	const BoxRenderable next( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	EXPECT_EQ( next.GetRenderHandle(), middleHandle );
}

TEST_F( RendererCullingTests, DeletingHalfOfManyKeepsTheRestFound )
{
	std::vector<unique<BoxRenderable>> boxes;
	for( int i = 0; i < 400; ++i )
	{
		const float x = static_cast<float>( i % 20 ) - 10.0f;
		const float y = static_cast<float>( i / 20 ) - 10.0f;
		boxes.push_back( new_unique<BoxRenderable>( m_Renderer, MakeBox( Vec3( x * 0.25f, y * 0.25f, -5.0f ), 0.1f ) ) );
	}
	EXPECT_EQ( GetVisible( MakeView() ).size(), boxes.size() );

	// Note: Removes them from the tree one by one between two frames, without building it again
	for( u64 i = 0; i < boxes.size(); i += 2 )
	{
		boxes[i].reset();
	}

	const std::vector<const Renderable*> visible = GetVisible( MakeView() );
	EXPECT_EQ( visible.size(), boxes.size() / 2 );
	for( u64 i = 1; i < boxes.size(); i += 2 )
	{
		EXPECT_TRUE( Holds( visible, boxes[i].get() ) );
	}
}

TEST_F( RendererCullingTests, EachRendererOnlyHasItsOwn )
{
	const BoundingBox   ahead = MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f );
	Renderer            other;
	const BoxRenderable mine( m_Renderer, ahead );
	const BoxRenderable others( other, ahead );
	EXPECT_EQ( GetVisible( MakeView() ), std::vector<const Renderable*>{ &mine } );
	EXPECT_EQ( other.GetRenderable( others.GetRenderHandle() ), &others );
	EXPECT_EQ( other.GetRenderableCount(), 1u );
}

// Note: Without an app, nothing finds the shader for picking
TEST_F( RendererCullingTests, ARendererAlonePicksNothing )
{
	const BoxRenderable box( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	TestCamera          camera;
	m_Renderer.RegisterCamera( camera );
	EXPECT_EQ( m_Renderer.Editor_Pick( Vec2( 10.0f, 10.0f ), 2 ).renderable, nullptr );
}

TEST_F( RendererCullingTests, RegisteringOrUnregisteringAgainDoesNothing )
{
	BoxRenderable box( m_Renderer, MakeBox( Vec3::V_Front * Scalar( 5.0f ), 0.5f ) );
	const u32     handle = box.GetRenderHandle();
	m_Renderer.RegisterRenderable( box );
	EXPECT_EQ( box.GetRenderHandle(), handle );
	EXPECT_EQ( m_Renderer.GetRenderableCount(), 1u );

	m_Renderer.UnregisterRenderable( box );
	m_Renderer.UnregisterRenderable( box );
	EXPECT_EQ( box.GetRenderHandle(), Renderable::kNoHandle );
	EXPECT_EQ( m_Renderer.GetRenderableCount(), 0u );
}

TEST_F( RendererCullingTests, CamerasAndLightsAreThereOnce )
{
	class TestLight : public RenderLight
	{
	public:
		LightParameters GetLightParameters() const override { return LightParameters(); }
	};

	// Note: The renderer uses the first camera
	TestCamera first;
	TestCamera second;
	m_Renderer.RegisterCamera( first );
	m_Renderer.RegisterCamera( first );
	m_Renderer.RegisterCamera( second );
	EXPECT_EQ( m_Renderer.GetCamera(), &first );
	m_Renderer.UnregisterCamera( first );
	EXPECT_EQ( m_Renderer.GetCamera(), &second );
	m_Renderer.UnregisterCamera( second );
	m_Renderer.UnregisterCamera( second );
	EXPECT_EQ( m_Renderer.GetCamera(), nullptr );

	TestLight light;
	m_Renderer.RegisterLight( light );
	m_Renderer.RegisterLight( light );
	EXPECT_EQ( m_Renderer.GetLights(), std::vector<RenderLight*>{ &light } );
	m_Renderer.UnregisterLight( light );
	EXPECT_TRUE( m_Renderer.GetLights().empty() );
}
