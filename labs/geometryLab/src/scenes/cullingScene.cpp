#include "cullingScene.h"

#include <core/editor/debugDraw.h>
#include <core/math/boundingBox.h>
#include <core/math/conversions.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/frustum.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>
#include <random>

namespace
{
Frustum MakeCameraFrustum( const Matrix44& matrix )
{
	return Frustum( MakePerspective( ToRadians( 50.0f ), 1.6f, 0.3f, 12.0f ) ).Transformed( matrix );
}

BoundingBox GetWorldBox( const OrientedBox& box )
{
	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );

	BoundingBox bounds;
	for( const Vec3& corner : corners )
	{
		bounds.Add( corner );
	}
	return bounds;
}

} // namespace

CullingScene::CullingScene()
{
	AddSetup( GetName(), "What the camera sees is green, and what is skipped is gray." );
	SetHelp( "This is how the renderer chooses what to draw: a dynamic tree of the boxes around each item finds the ones that aren't "
	         "outside. A rotated box has a much larger one around it, so some are kept though they are out of view. The exact test "
	         "then skips those too, in orange." );

	m_Camera = AddHandle( "Camera", Vec3( 0.0f, 1.5f, 9.0f ) );
	SetPath( m_Camera, [start = GetHandlePosition( m_Camera )]( float time ) {
		return ScaledTransform( RigidTransform( start, GetQuatFromEuler( Vec3( 0.0f, 30.0f * sinf( time * 0.4f ), 0.0f ) ) ), Vec3::V_One );
	} );
	Build();
}

void CullingScene::Build()
{
	m_Items.clear();
	m_Tree.Clear();

	std::mt19937                          random( 3 );
	std::uniform_real_distribution<float> angle( 0.0f, 180.0f );
	std::uniform_real_distribution<float> speed( -40.0f, 40.0f );
	const float                           spacing = 1.2f;
	const float                           offset  = 0.5f * spacing * static_cast<float>( m_Side - 1 );
	for( int x = 0; x < m_Side; ++x )
	{
		for( int z = 0; z < m_Side; ++z )
		{
			Item item;
			item.center = Vec3( static_cast<float>( x ) * spacing - offset, 0.0f, static_cast<float>( z ) * spacing - offset );
			item.yaw    = angle( random );
			item.speed  = speed( random );
			item.leaf   = m_Tree.Add( GetWorldBox( GetItemBox( item ) ), static_cast<u32>( m_Items.size() ) );
			m_Items.push_back( item );
		}
	}
}

OrientedBox CullingScene::GetItemBox( const Item& item ) const
{
	BoundingBox unit;
	unit.Add( Vec3( -0.55f, -0.12f, -0.12f ) );
	unit.Add( Vec3( 0.55f, 0.12f, 0.12f ) );
	return OrientedBox( unit ).Transformed( MakeTranslation( item.center ) * GetMatrix44FromEuler( Vec3( 0.0f, item.yaw, 0.0f ), EulerOrder::XYZ ) );
}

void CullingScene::Update()
{
	if( IsAnimated() )
	{
		for( Item& item : m_Items )
		{
			item.yaw += item.speed / 60.0f;
			m_Tree.Move( item.leaf, GetWorldBox( GetItemBox( item ) ) );
		}
	}

	const Frustum     frustum = MakeCameraFrustum( GetHandleMatrix( m_Camera ) );
	std::vector<bool> bFound( m_Items.size(), false );
	m_Stats = BvhStats();
	for( const u32 item : m_Tree.Query( frustum, &m_Stats ) )
	{
		bFound[item] = true;
	}

	m_Kept        = 0;
	m_Culled      = 0;
	m_CulledExact = 0;
	m_Missed      = 0;
	for( u32 i = 0; i < m_Items.size(); ++i )
	{
		const OrientedBox box = GetItemBox( m_Items[i] );

		// Note: Compares the tree with testing every world box. The tree should find every box that isn't outside
		if( !bFound[i] && GetFrustumSide( frustum, AxisAlignedBox( GetWorldBox( box ) ) ) != FrustumSide::Outside )
		{
			++m_Missed;
		}

		const bool   bExactOut = bFound[i] && m_bExact && GetFrustumSide( frustum, box ) == FrustumSide::Outside;
		const Color* color     = &Color::V_Green;
		if( !bFound[i] )
		{
			++m_Culled;
			color = &Color::V_Gray;
		}
		else if( bExactOut )
		{
			++m_CulledExact;
			color = &Color::V_Orange;
		}
		else
		{
			++m_Kept;
		}
		debugDraw::DrawOrientedBox( box, *color );
	}

	debugDraw::DrawFrustum( frustum, Color::V_White );
}

void CullingScene::DrawWindow()
{
	if( ImGui::SliderInt( "Grid side", &m_Side, 4, 40 ) )
	{
		Build();
	}
	ImGui::Checkbox( "Exact boxes", &m_bExact );
}

void CullingScene::DrawDetails()
{
	ImGui::Text( "%llu boxes: %u drawn, %u culled by the tree", static_cast<unsigned long long>( m_Items.size() ), m_Kept, m_Culled );
	if( m_bExact )
	{
		ImGui::Text( "%u more culled by the exact test", m_CulledExact );
	}
	ImGui::Text( "Visited %u nodes and tested %u leaves", m_Stats.nodesVisited, m_Stats.itemsTested );
	ImGui::Text( "Dropped by the tree though in view: %u", m_Missed );
}
