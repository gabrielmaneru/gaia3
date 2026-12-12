#include "bvhScene.h"

#include <editor/debugDraw.h>
#include <gfx/color.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/shapes/frustum.h>

#include <imgui.h>

#include <cfloat>
#include <math.h>
#include <random>

namespace
{
Triangle GetModelTriangle( const ModelData& model, u32 triangle )
{
	return Triangle( model.positions[model.indices[triangle * 3]], model.positions[model.indices[triangle * 3 + 1]], model.positions[model.indices[triangle * 3 + 2]] );
}

Frustum MakeQueryFrustum( const Matrix44& matrix )
{
	return Frustum( MakePerspective( ToRadians( 40.0f ), 1.5f, 0.5f, 6.0f ) ).Transformed( matrix );
}

} // namespace

BvhScene::BvhScene()
{
	m_Ray     = AddHandle( "Ray", Vec3( -5.0f, 0.3f, 0.2f ) );
	m_Frustum = AddHandle( "Frustum", Vec3( 0.0f, 0.5f, 6.0f ) );
	Build();
}

const char* BvhScene::GetDescription() const
{
	return "Each node's box holds its two children's, down to one item per leaf. Step through the depths to see the "
	       "tree split the items, then move the ray or the frustum with the gizmo: the counts show how few nodes and "
	       "items a query visits. The static tree splits by surface area, the dynamic one moves its spheres in boxes "
	       "fattened a little, so most frames change nothing.";
}

const char* BvhScene::GetItemsName( Items items )
{
	switch( items )
	{
	case Items::Spheres:
		return "Spheres";
	case Items::Teapot:
	case Items::Suzanne:
	case Items::Bunny:
	case Items::Dragon:
		return GetLabModelName( GetItemsModel( items ) );
	case Items::Count:
		break;
	}
	return "";
}

LabModel BvhScene::GetItemsModel( Items items )
{
	// Note: The models after the cylinder, in Items' order
	return static_cast<LabModel>( static_cast<u32>( LabModel::Teapot ) + static_cast<u32>( items ) - static_cast<u32>( Items::Teapot ) );
}

void BvhScene::Build()
{
	m_Starts.clear();
	m_Spheres.clear();
	m_Leaves.clear();
	m_Dynamic.Clear();
	m_Frame = 0;

	std::vector<BoundingBox> bounds;
	if( m_Items == Items::Spheres )
	{
		std::mt19937                          random( 1 );
		std::uniform_real_distribution<float> spread( -3.0f, 3.0f );
		std::uniform_real_distribution<float> size( 0.08f, 0.25f );
		for( int i = 0; i < m_Count; ++i )
		{
			m_Starts.push_back( Vec3( spread( random ), spread( random ), spread( random ) ) );
			m_Spheres.push_back( Sphere( m_Starts.back(), size( random ) ) );

			BoundingBox box;
			box.Add( m_Spheres.back().center - Vec3( Scalar( m_Spheres.back().radius ) ) );
			box.Add( m_Spheres.back().center + Vec3( Scalar( m_Spheres.back().radius ) ) );
			bounds.push_back( box );
			m_Leaves.push_back( m_Dynamic.Add( box, static_cast<u32>( i ) ) );
		}
	}
	else
	{
		const ModelData& model = GetLabModel( GetItemsModel( m_Items ) );
		for( u32 i = 0; i < model.GetTriangleCount(); ++i )
		{
			const Triangle triangle = GetModelTriangle( model, i );
			BoundingBox    box;
			box.Add( triangle.a );
			box.Add( triangle.b );
			box.Add( triangle.c );
			bounds.push_back( box );
		}
	}
	m_Static.Build( bounds );
}

void BvhScene::MoveSpheres()
{
	++m_Frame;
	const float time = static_cast<float>( m_Frame ) / 60.0f;
	for( u32 i = 0; i < m_Spheres.size(); ++i )
	{
		// Note: Each on its own loop around its start, at its own speed
		const float speed   = 0.5f + 0.1f * static_cast<float>( i % 7 );
		const float phase   = static_cast<float>( i ) * 1.7f;
		const Vec3  center  = m_Starts[i] + Vec3( sinf( time * speed + phase ), cosf( time * speed * 0.7f + phase ), sinf( time * speed * 1.3f ) ) * Scalar( 0.6f );
		const Vec3  move    = center - m_Spheres[i].center;
		m_Spheres[i].center = center;

		BoundingBox box;
		box.Add( center - Vec3( Scalar( m_Spheres[i].radius ) ) );
		box.Add( center + Vec3( Scalar( m_Spheres[i].radius ) ) );
		m_Dynamic.Move( m_Leaves[i], box, move );
	}
}

void BvhScene::RunQuery( const Bvh& tree )
{
	m_Stats = BvhStats();
	m_bHit  = false;
	m_Found.clear();

	const ModelData* model = m_Items == Items::Spheres ? nullptr : &GetLabModel( GetItemsModel( m_Items ) );
	if( m_Query == Query::Ray )
	{
		const Ray ray = MakeLabRay( GetHandleMatrix( m_Ray ) );
		m_bHit        = tree.Raycast(
		    ray, FLT_MAX, [&]( u32 item, float& distance ) {
			    RayHit     hit;
			    const bool bHit = m_Items == Items::Spheres ? Raycast( ray, m_Spheres[item], hit ) : Raycast( ray, GetModelTriangle( *model, item ), hit );
			    if( !bHit || hit.distance >= distance )
				    return false;

			    distance  = hit.distance;
			    m_Hit     = hit;
			    m_HitItem = item;
			    return true;
		    },
		    &m_Stats );
		return;
	}

	// Note: The tree finds the items whose boxes aren't outside, then each sphere is tested itself
	const Frustum frustum = MakeQueryFrustum( GetHandleMatrix( m_Frustum ) );
	tree.Query(
	    frustum,
	    [&]( u32 item ) {
		    if( m_Items != Items::Spheres || GetFrustumSide( frustum, m_Spheres[item] ) != FrustumSide::Outside )
		    {
			    m_Found.push_back( item );
		    }
	    },
	    &m_Stats );
}

void BvhScene::DrawDepth( const Bvh& tree, u32 depth ) const
{
	static const Color* const kColors[] = { &Color::V_Red, &Color::V_Orange, &Color::V_Yellow, &Color::V_Green, &Color::V_Cyan, &Color::V_Blue, &Color::V_Purple, &Color::V_Magenta };
	if( tree.GetRoot() == Bvh::kNoNode )
		return;

	const Color&                     color = *kColors[depth % 8];
	std::vector<std::pair<u32, u32>> stack = { { tree.GetRoot(), 0 } };
	while( !stack.empty() )
	{
		const auto [node, nodeDepth] = stack.back();
		stack.pop_back();
		if( nodeDepth == depth )
		{
			debugDraw::DrawAxisAlignedBox( AxisAlignedBox( tree.GetNodeBounds( node ) ), color );
			continue;
		}
		if( !tree.IsLeaf( node ) )
		{
			stack.push_back( { tree.GetChild( node, 0 ), nodeDepth + 1 } );
			stack.push_back( { tree.GetChild( node, 1 ), nodeDepth + 1 } );
		}
	}
}

void BvhScene::Update()
{
	if( UsesDynamicTree() && m_bMoving )
	{
		MoveSpheres();
	}

	if( UsesDynamicTree() )
	{
		RunQuery( m_Dynamic );
		m_TreeDepth = m_Dynamic.GetRoot() == Bvh::kNoNode ? 0 : m_Dynamic.GetHeight( m_Dynamic.GetRoot() );
		DrawDepth( m_Dynamic, static_cast<u32>( m_Depth ) );
	}
	else
	{
		RunQuery( m_Static );
		m_TreeDepth = m_Static.GetRoot() == Bvh::kNoNode ? 0 : m_Static.GetHeight( m_Static.GetRoot() );
		DrawDepth( m_Static, static_cast<u32>( m_Depth ) );
	}

	// Note: Found spheres in green, the hit one or triangle in yellow
	if( m_Items == Items::Spheres )
	{
		std::vector<bool> found( m_Spheres.size(), false );
		for( u32 item : m_Found )
		{
			found[item] = true;
		}
		for( u32 i = 0; i < m_Spheres.size(); ++i )
		{
			const bool   bHit  = m_bHit && m_Query == Query::Ray && i == m_HitItem;
			const Color& color = bHit ? Color::V_Yellow : found[i] ? Color::V_Green
			                                                       : Color::V_LightBlue;
			debugDraw::DrawSphere( m_Spheres[i], color );
		}
	}
	else
	{
		const ModelData& model = GetLabModel( GetItemsModel( m_Items ) );
		DrawLabModel( model, model.positions, Color::V_LightGray, m_bHit ? m_HitItem : kNoTriangle );
	}

	if( m_Query == Query::Ray )
	{
		const Ray ray = MakeLabRay( GetHandleMatrix( m_Ray ) );
		if( m_bHit )
		{
			debugDraw::DrawLine( ray.origin, m_Hit.point, Color::V_White, false );
			DrawLabPoint( m_Hit.point, Color::V_Yellow );
		}
		else
		{
			debugDraw::DrawRay( ray, 12.0f, Color::V_White );
		}
		DrawLabPoint( ray.origin, Color::V_White );
	}
	else
	{
		debugDraw::DrawFrustum( MakeQueryFrustum( GetHandleMatrix( m_Frustum ) ), Color::V_White );
	}
}

void BvhScene::DrawWindow()
{
	bool bRebuild = false;
	if( ImGui::BeginCombo( "Items", GetItemsName( m_Items ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( Items::Count ); ++i )
		{
			const Items items = static_cast<Items>( i );
			if( ImGui::Selectable( GetItemsName( items ), items == m_Items ) )
			{
				m_Items  = items;
				bRebuild = true;
			}
		}
		ImGui::EndCombo();
	}

	if( m_Items == Items::Spheres )
	{
		bRebuild = ImGui::SliderInt( "Count", &m_Count, 2, 1000 ) || bRebuild;
		// Note: The static tree holds where the spheres started, so going back to it puts them there
		bRebuild = ImGui::Checkbox( "Dynamic tree", &m_bDynamic ) || bRebuild;
		if( m_bDynamic )
		{
			ImGui::SameLine();
			ImGui::Checkbox( "Moving", &m_bMoving );
		}
	}
	if( bRebuild )
	{
		Build();
	}

	if( ImGui::BeginCombo( "Query", m_Query == Query::Ray ? "Ray" : "Frustum" ) )
	{
		if( ImGui::Selectable( "Ray", m_Query == Query::Ray ) )
			m_Query = Query::Ray;
		if( ImGui::Selectable( "Frustum", m_Query == Query::Frustum ) )
			m_Query = Query::Frustum;
		ImGui::EndCombo();
	}
	m_Depth = Min( m_Depth, static_cast<int>( m_TreeDepth ) );
	ImGui::SliderInt( "Depth", &m_Depth, 0, static_cast<int>( m_TreeDepth ) );

	const u32 itemCount = m_Items == Items::Spheres ? static_cast<u32>( m_Spheres.size() ) : static_cast<u32>( GetLabModel( GetItemsModel( m_Items ) ).GetTriangleCount() );
	const u32 nodeCount = itemCount == 0 ? 0 : 2 * itemCount - 1;
	ImGui::Text( "%u items, %u nodes, %u deep", itemCount, nodeCount, m_TreeDepth );
	ImGui::Text( "Visited %u nodes and tested %u items", m_Stats.nodesVisited, m_Stats.itemsTested );
	if( m_Query == Query::Ray )
	{
		if( m_bHit )
		{
			ImGui::Text( "Hit item %u at %.3f", m_HitItem, m_Hit.distance );
		}
		else
		{
			ImGui::TextUnformatted( "Missed" );
		}
	}
	else
	{
		ImGui::Text( "Found %llu items", static_cast<unsigned long long>( m_Found.size() ) );
	}
}
