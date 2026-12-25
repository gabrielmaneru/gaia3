#include <gtest/gtest.h>

#include <core/gfx/material.h>
#include <core/gfx/renderer/drawList.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/gfx/shader.h>

#include <vector>

namespace
{
// Note: Adds one drawable for each element, with a box of one unit around its center. It draws nothing
class ElementsRenderable : public Renderable
{
public:
	struct Element
	{
		const MaterialEntry* material = nullptr;
		Vec3                 center;
	};

	explicit ElementsRenderable( std::vector<Element> elements )
	    : m_Elements( std::move( elements ) )
	{
	}

	void GatherDrawables( DrawableWriter& writer ) const override
	{
		for( u32 i = 0; i < m_Elements.size(); ++i )
		{
			BoundingBox box;
			box.Add( m_Elements[i].center - Vec3( Scalar( 0.5f ) ) );
			box.Add( m_Elements[i].center + Vec3( Scalar( 0.5f ) ) );
			writer.Add( i, m_Elements[i].material, box );
		}
	}

	Matrix44 GetModelMatrix() const override { return Matrix44(); }
	void     Draw( const DrawContext&, const Drawable&, DrawPass ) const override {}

private:
	std::vector<Element> m_Elements;
};

MaterialEntry MakeMaterial( const shared<Shader>& shader, bool bCutout = false )
{
	MaterialEntry material;
	material.shader.Set( shader );
	if( bCutout )
	{
		material.data.opacityTexture = "testMask";
	}
	return material;
}

// Note: A point in front of a camera at the origin that looks down -Z
Vec3 Ahead( float distance )
{
	return Vec3::V_Front * Scalar( distance );
}

constexpr u32 kMain   = 1u << static_cast<u32>( DrawPass::Main );
constexpr u32 kShadow = 1u << static_cast<u32>( DrawPass::Shadow );

std::vector<u32> GetElements( const DrawList& list, DrawPass pass, DrawBucket bucket )
{
	std::vector<u32> elements;
	for( const u32 index : list.GetQueue( pass, bucket ) )
	{
		elements.push_back( list.GetDrawables()[index].element );
	}
	return elements;
}

DrawList MakeList( const std::vector<const Renderable*>& renderables, u32 passMask )
{
	DrawList list;
	list.SetView( DrawPass::Main, Vec3::V_Zero, Vec3::V_Front );
	for( const Renderable* renderable : renderables )
	{
		list.Gather( *renderable, passMask );
	}
	list.Sort();
	return list;
}

} // namespace

TEST( DrawListTests, CutoutsGoInTheirOwnBucketAfterOpaque )
{
	const shared<Shader>     shader = new_shared<Shader>( "lit" );
	const MaterialEntry      solid  = MakeMaterial( shader );
	const MaterialEntry      leaves = MakeMaterial( shader, true );
	const ElementsRenderable tree( { { &leaves, Ahead( 2.0f ) }, { &solid, Ahead( 3.0f ) } } );

	const DrawList list = MakeList( { &tree }, kMain );
	EXPECT_EQ( GetElements( list, DrawPass::Main, DrawBucket::Opaque ), std::vector<u32>{ 1 } );
	EXPECT_EQ( GetElements( list, DrawPass::Main, DrawBucket::Cutout ), std::vector<u32>{ 0 } );
	EXPECT_EQ( list.GetStats( DrawPass::Main ).draws, 2u );
}

TEST( DrawListTests, SortsByShaderThenMaterialThenFrontToBack )
{
	const shared<Shader> lit   = new_shared<Shader>( "lit" );
	const shared<Shader> unlit = new_shared<Shader>( "unlit" );
	const MaterialEntry  stone = MakeMaterial( lit );
	const MaterialEntry  glow  = MakeMaterial( unlit );
	const MaterialEntry  wood  = MakeMaterial( lit );

	// Note: Shaders and materials are numbered in the order they appear: lit before unlit, and stone, glow and then wood
	const ElementsRenderable first( { { &stone, Ahead( 5.0f ) }, { &glow, Ahead( 1.0f ) }, { &wood, Ahead( 2.0f ) } } );
	const ElementsRenderable second( { { &stone, Ahead( 1.0f ) }, { &wood, Ahead( 9.0f ) }, { &glow, Ahead( 4.0f ) } } );

	const DrawList                    list = MakeList( { &first, &second }, kMain );
	std::vector<const MaterialEntry*> materials;
	std::vector<float>                depths;
	for( const u32 index : list.GetQueue( DrawPass::Main, DrawBucket::Opaque ) )
	{
		materials.push_back( list.GetDrawables()[index].material );
		depths.push_back( -list.GetDrawables()[index].bounds.GetCenter().z );
	}

	const std::vector<const MaterialEntry*> expectedMaterials = { &stone, &stone, &wood, &wood, &glow, &glow };
	const std::vector<float>                expectedDepths    = { 1.0f, 5.0f, 2.0f, 9.0f, 1.0f, 4.0f };
	EXPECT_EQ( materials, expectedMaterials );
	EXPECT_EQ( depths, expectedDepths );

	const DrawPassStats& stats = list.GetStats( DrawPass::Main );
	EXPECT_EQ( stats.draws, 6u );
	EXPECT_EQ( stats.shaderSwitches, 2u );
	EXPECT_EQ( stats.materialSwitches, 3u );
}

TEST( DrawListTests, TheSameSceneSortsTheSameEveryFrame )
{
	const shared<Shader>     shader = new_shared<Shader>( "lit" );
	const MaterialEntry      a      = MakeMaterial( shader );
	const MaterialEntry      b      = MakeMaterial( shader );
	const ElementsRenderable crates( { { &a, Ahead( 3.0f ) }, { &b, Ahead( 3.0f ) }, { &a, Ahead( 3.0f ) }, { &b, Ahead( 1.0f ) } } );

	const DrawList first  = MakeList( { &crates }, kMain );
	const DrawList second = MakeList( { &crates }, kMain );
	EXPECT_EQ( first.GetQueue( DrawPass::Main, DrawBucket::Opaque ), second.GetQueue( DrawPass::Main, DrawBucket::Opaque ) );

	// Note: Drawables with the same key keep the order they were added in
	EXPECT_EQ( GetElements( first, DrawPass::Main, DrawBucket::Opaque ), ( std::vector<u32>{ 0, 2, 3, 1 } ) );
}

TEST( DrawListTests, ARenderableInBothPassesIsGatheredOnce )
{
	const shared<Shader>     shader = new_shared<Shader>( "lit" );
	const MaterialEntry      stone  = MakeMaterial( shader );
	const ElementsRenderable wall( { { &stone, Ahead( 1.0f ) }, { &stone, Ahead( 4.0f ) } } );

	DrawList list;
	list.SetView( DrawPass::Main, Vec3::V_Zero, Vec3::V_Front );

	// Note: The light is behind the far end of the wall, and looks back toward the camera
	list.SetView( DrawPass::Shadow, Ahead( 10.0f ), Vec3::V_Back );
	list.Gather( wall, kMain | kShadow );
	list.Sort();

	EXPECT_EQ( list.GetDrawables().size(), 2u );
	EXPECT_EQ( GetElements( list, DrawPass::Main, DrawBucket::Opaque ), ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( GetElements( list, DrawPass::Shadow, DrawBucket::Opaque ), ( std::vector<u32>{ 1, 0 } ) );
}

TEST( DrawListTests, OnlyThePassesGatheredForGetTheDrawables )
{
	const shared<Shader>     shader = new_shared<Shader>( "lit" );
	const MaterialEntry      stone  = MakeMaterial( shader );
	const ElementsRenderable caster( { { &stone, Ahead( 1.0f ) } } );
	const ElementsRenderable hidden( { { &stone, Ahead( 2.0f ) } } );

	DrawList list;
	list.Gather( caster, kShadow );
	list.Gather( hidden, 0 );
	list.Sort();

	EXPECT_EQ( list.GetDrawables().size(), 1u );
	EXPECT_TRUE( list.GetQueue( DrawPass::Main, DrawBucket::Opaque ).empty() );
	EXPECT_EQ( list.GetQueue( DrawPass::Shadow, DrawBucket::Opaque ).size(), 1u );
}

TEST( DrawListTests, ANullMaterialAddsNothing )
{
	const ElementsRenderable empty( { { nullptr, Ahead( 1.0f ) } } );
	const DrawList           list = MakeList( { &empty }, kMain );
	EXPECT_TRUE( list.GetDrawables().empty() );
	EXPECT_EQ( list.GetStats( DrawPass::Main ).draws, 0u );
}

TEST( DrawListTests, TheShadowPassOrdersByMaterialWithOneShader )
{
	const shared<Shader> lit   = new_shared<Shader>( "lit" );
	const shared<Shader> unlit = new_shared<Shader>( "unlit" );
	const MaterialEntry  stone = MakeMaterial( lit );
	const MaterialEntry  glow  = MakeMaterial( unlit );
	const MaterialEntry  wood  = MakeMaterial( lit );

	// Note: The main pass would draw both lit materials before glow. The shadow pass uses the order in which the materials appear
	const ElementsRenderable scene( { { &stone, Ahead( 1.0f ) }, { &glow, Ahead( 2.0f ) }, { &wood, Ahead( 3.0f ) }, { &glow, Ahead( 4.0f ) } } );

	DrawList list;
	list.SetView( DrawPass::Main, Vec3::V_Zero, Vec3::V_Front );
	list.SetView( DrawPass::Shadow, Vec3::V_Zero, Vec3::V_Front );
	list.Gather( scene, kMain | kShadow );
	list.Sort();

	EXPECT_EQ( GetElements( list, DrawPass::Main, DrawBucket::Opaque ), ( std::vector<u32>{ 0, 2, 1, 3 } ) );
	EXPECT_EQ( GetElements( list, DrawPass::Shadow, DrawBucket::Opaque ), ( std::vector<u32>{ 0, 1, 3, 2 } ) );

	const DrawPassStats& stats = list.GetStats( DrawPass::Shadow );
	EXPECT_EQ( stats.draws, 4u );
	EXPECT_EQ( stats.shaderSwitches, 1u );
	EXPECT_EQ( stats.materialSwitches, 3u );
}
