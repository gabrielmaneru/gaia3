#include "bvhScene.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/shapes/frustum.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <cfloat>
#include <math.h>
#include <random>
#include <utility>

namespace
{
// Note: Makes the models as large as the space that the spheres are in
const Matrix44 kModelMatrix = MakeScale( Vec3::V_One * Scalar( 3.0f ) );

Frustum MakeQueryFrustum( const Matrix44& matrix )
{
	return Frustum( MakePerspective( ToRadians( 40.0f ), 1.5f, 0.5f, 6.0f ) ).Transformed( matrix );
}

} // namespace

BvhScene::BvhScene()
{
	AddSetup( GetName(), "A ray or a frustum only tests the few items whose boxes it reaches, and skips the rest." ).view.distance = 14.0f;
	SetHelp( "It is a tree of boxes. Each node's box holds its two children's, down to one item per leaf. The static tree splits by surface area. The "
	         "dynamic one moves its spheres in boxes that are a bit larger, so most frames change nothing. A frustum takes all that is in a green box without more tests, looks into the orange ones, and skips "
	         "the gray ones." );

	m_Ray     = AddHandle( "Ray", Vec3( -5.0f, 0.3f, 0.2f ) );
	m_Frustum = AddHandle( "Frustum", Vec3( 0.0f, 0.5f, 6.0f ) );
	for( const u32 handle : { m_Ray, m_Frustum } )
	{
		SetPath( handle, [start = GetHandlePosition( handle )]( float time ) {
			const Vec3 euler( 0.0f, 15.0f * sinf( time * 0.4f ), 10.0f * sinf( time * 0.3f ) );
			return ScaledTransform( RigidTransform( start, GetQuatFromEuler( euler ) ), Vec3::V_One );
		} );
	}
	Build();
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
	// Note: The models of Items come after its cylinder, in the same order as in LabModel
	return static_cast<LabModel>( static_cast<u32>( LabModel::Teapot ) + static_cast<u32>( items ) - static_cast<u32>( Items::Teapot ) );
}

Triangle BvhScene::GetModelTriangle( u32 triangle ) const
{
	const u32* corners = &GetLabModel( GetItemsModel( m_Items ) ).indices[triangle * 3];
	return Triangle( m_Points[corners[0]], m_Points[corners[1]], m_Points[corners[2]] );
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
		std::uniform_real_distribution<float> size( 0.15f, 0.35f );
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
		const LabMesh& model = GetLabModel( GetItemsModel( m_Items ) );
		m_Points             = GetLabModelPoints( model, kModelMatrix );
		for( u32 i = 0; i < model.GetTriangleCount(); ++i )
		{
			const Triangle triangle = GetModelTriangle( i );
			BoundingBox    box;
			box.Add( triangle.a );
			box.Add( triangle.b );
			box.Add( triangle.c );
			bounds.push_back( box );
		}
	}
	m_Static.Build( bounds );

	ChooseLevels();
}

void BvhScene::ChooseLevels()
{
	// Note: Every level of the spheres' tree, and the first ones of a model's. A frustum stops at the boxes that are inside or outside, so it can
	// go deeper
	constexpr int kSphereLevels  = 20;
	constexpr int kRayLevels     = 7;
	constexpr int kFrustumLevels = 11;
	m_Levels                     = m_Items == Items::Spheres ? kSphereLevels : ( m_Query == Query::Ray ? kRayLevels : kFrustumLevels );
}

void BvhScene::MoveSpheres()
{
	++m_Frame;
	const float time = static_cast<float>( m_Frame ) / 60.0f;
	for( u32 i = 0; i < m_Spheres.size(); ++i )
	{
		// Note: Each sphere goes around its start position, at its own speed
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

	if( m_Query == Query::Ray )
	{
		const Ray ray = MakeLabRay( GetHandleMatrix( m_Ray ) );
		m_bHit        = tree.Raycast(
		    ray, FLT_MAX, [&]( u32 item, float& distance ) {
			    RayHit     hit;
			    const bool bHit = m_Items == Items::Spheres ? Raycast( ray, m_Spheres[item], hit ) : Raycast( ray, GetModelTriangle( item ), hit );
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

	// Note: Only the details show what is found in a model, and in Debug it takes most of a frame
	if( m_Items != Items::Spheres && !ShowsDetails() )
		return;

	// Note: The tree finds the items whose boxes aren't outside. Then each sphere is tested, but a model has too many triangles for it
	const Frustum    frustum = MakeQueryFrustum( GetHandleMatrix( m_Frustum ) );
	std::vector<u32> items   = tree.Query( frustum, &m_Stats );
	if( m_Items != Items::Spheres )
	{
		m_Found = std::move( items );
		return;
	}
	for( const u32 item : items )
	{
		if( GetFrustumSide( frustum, m_Spheres[item] ) != FrustumSide::Outside )
		{
			m_Found.push_back( item );
		}
	}
}

void BvhScene::DrawTree( const Bvh& tree ) const
{
	static const Color* const kColors[] = { &Color::V_Red, &Color::V_Orange, &Color::V_Yellow, &Color::V_Green, &Color::V_Cyan, &Color::V_Blue, &Color::V_Purple, &Color::V_Magenta };

	constexpr float kFade     = 0.75f;
	constexpr float kLines    = 0.5f;
	constexpr float kFaintest = 0.08f;

	// Note: Only the boxes with a few items are filled, and the last levels drawn of a large tree, as the larger ones would cover the rest
	constexpr u32   kHighestFilled = 2;
	constexpr int   kFilledLevels  = 3;
	constexpr float kFillAlpha     = 0.12f;

	if( tree.GetRoot() == Bvh::kNoNode )
		return;

	const Ray                        ray      = MakeLabRay( GetHandleMatrix( m_Ray ) );
	const Frustum                    frustum  = MakeQueryFrustum( GetHandleMatrix( m_Frustum ) );
	const float                      farthest = m_bHit ? m_Hit.distance : FLT_MAX;
	std::vector<std::pair<u32, int>> stack    = { { tree.GetRoot(), 0 } };
	while( !stack.empty() )
	{
		const auto [node, level] = stack.back();
		stack.pop_back();

		const AxisAlignedBox box( tree.GetNodeBounds( node ) );
		const Color*         color   = kColors[level % 8];
		bool                 bFilled = false;
		bool                 bWhole  = false;
		if( m_Query == Query::Ray )
		{
			RayHit     hit;
			const bool bSmall = tree.GetHeight( node ) <= kHighestFilled || level + kFilledLevels >= m_Levels;
			bFilled           = m_bFilled && bSmall && Raycast( ray, box, hit ) && hit.distance <= farthest;
		}
		else
		{
			// Note: The query doesn't go into the boxes that are completely inside or outside
			const FrustumSide side = GetFrustumSide( frustum, box );
			bWhole                 = side != FrustumSide::Crossing;
			bFilled                = m_bFilled && side == FrustumSide::Inside;
			color                  = side == FrustumSide::Outside ? &Color::V_Gray : ( bWhole ? &Color::V_Green : &Color::V_Orange );
		}
		debugDraw::DrawAxisAlignedBox( box, bFilled ? *color : color->WithAlpha( Max( kLines * powf( kFade, static_cast<float>( level ) ), kFaintest ) ) );
		if( bFilled )
		{
			debugDraw::DrawAxisAlignedBox( box, color->WithAlpha( kFillAlpha ), true, true );
		}
		if( !bWhole && !tree.IsLeaf( node ) && level + 1 < m_Levels )
		{
			stack.push_back( { tree.GetChild( node, 0 ), level + 1 } );
			stack.push_back( { tree.GetChild( node, 1 ), level + 1 } );
		}
	}
}

void BvhScene::Update()
{
	if( UsesDynamicTree() && IsAnimated() )
	{
		MoveSpheres();
	}

	const Bvh& tree = UsesDynamicTree() ? static_cast<const Bvh&>( m_Dynamic ) : m_Static;
	RunQuery( tree );
	m_TreeDepth = tree.GetRoot() == Bvh::kNoNode ? 0 : tree.GetHeight( tree.GetRoot() );
	DrawTree( tree );

	// Note: The other spheres are faint, to see the tree. The ones found are green, and the sphere or triangle that was hit is yellow
	if( m_Items == Items::Spheres )
	{
		m_ModelView.Hide();
		constexpr float   kItemAlpha = 0.35f;
		std::vector<bool> found( m_Spheres.size(), false );
		for( u32 item : m_Found )
		{
			found[item] = true;
		}
		for( u32 i = 0; i < m_Spheres.size(); ++i )
		{
			Color color = found[i] ? Color::V_Green : Color::V_LightBlue.WithAlpha( kItemAlpha );
			if( m_bHit && m_Query == Query::Ray && i == m_HitItem )
			{
				color = Color::V_Yellow;
			}
			debugDraw::DrawSphere( m_Spheres[i], color );
			if( color.a == 1.0f )
			{
				debugDraw::DrawSphere( m_Spheres[i], color.WithAlpha( kItemAlpha ), true, true );
			}
		}
	}
	else
	{
		m_ModelView.Show( GetItemsModel( m_Items ), kModelMatrix );
		if( m_bHit && m_Query == Query::Ray )
		{
			const Triangle triangle = GetModelTriangle( m_HitItem );
			debugDraw::DrawTriangle( triangle.a, triangle.b, triangle.c, Color::V_Yellow, false );
		}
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
	}
	if( bRebuild )
	{
		Build();
	}

	if( ImGui::BeginCombo( "Query", m_Query == Query::Ray ? "Ray" : "Frustum" ) )
	{
		for( const Query query : { Query::Ray, Query::Frustum } )
		{
			if( ImGui::Selectable( query == Query::Ray ? "Ray" : "Frustum", query == m_Query ) )
			{
				m_Query = query;
				ChooseLevels();
			}
		}
		ImGui::EndCombo();
	}
	ImGui::Checkbox( "Fill the boxes", &m_bFilled );
	ImGui::SetItemTooltip( "The ones that the ray goes through, or that are completely inside the frustum" );
}

void BvhScene::DrawDetails()
{
	// Note: The static tree has the spheres at their start, so changing to it moves them back
	if( m_Items == Items::Spheres && ImGui::Checkbox( "Dynamic tree", &m_bDynamic ) )
	{
		Build();
	}

	const int levels = static_cast<int>( m_TreeDepth ) + 1;
	int       shown  = Min( m_Levels, levels );
	if( ImGui::SliderInt( "Levels", &shown, 1, levels ) )
	{
		m_Levels = shown;
	}

	const u32 itemCount = m_Items == Items::Spheres ? static_cast<u32>( m_Spheres.size() ) : GetLabModel( GetItemsModel( m_Items ) ).GetTriangleCount();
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
