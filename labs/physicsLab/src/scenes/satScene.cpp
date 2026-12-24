#include "satScene.h"

#include "labColliders.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/rigidTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/contacts/gjkEpaContacts.h>

#include <imgui.h>

#include <math.h>
#include <string>

namespace
{
const Color kFirstColor  = Color::V_LightBlue;
const Color kSecondColor = Color::V_White;

void DrawFace( const Polytope& polytope, const Polytope::Face& face, const Color& color )
{
	for( u32 i = 1; i + 1 < face.cornerCount; ++i )
	{
		debugDraw::DrawTriangle( polytope.GetCorner( face, 0 ), polytope.GetCorner( face, i ), polytope.GetCorner( face, i + 1 ), color.WithAlpha( 0.35f ), false );
	}
	for( u32 i = 0; i < face.cornerCount; ++i )
	{
		debugDraw::DrawLine( polytope.GetCorner( face, i ), polytope.GetCorner( face, i + 1 ), color, false );
	}
}

void DrawEdges( const Polytope& polytope, u32 direction, const Color& color )
{
	for( u32 i = 0; i < polytope.edgeCount; ++i )
	{
		if( polytope.edges[i].direction == direction )
		{
			debugDraw::DrawLine( polytope.vertices[polytope.edges[i].from], polytope.vertices[polytope.edges[i].to], color, false );
		}
	}
}

Vec3 GetFarthestVertex( const Polytope& polytope, const Vec3& direction )
{
	Vec3 farthest = polytope.vertices[0];
	for( u32 i = 1; i < polytope.vertexCount; ++i )
	{
		farthest = polytope.vertices[i].Dot( direction ) > farthest.Dot( direction ) ? polytope.vertices[i] : farthest;
	}
	return farthest;
}

Vec3 GetCenter( const Polytope& polytope )
{
	Vec3 sum = Vec3::V_Zero;
	for( u32 i = 0; i < polytope.vertexCount; ++i )
	{
		sum += polytope.vertices[i];
	}
	return sum * Scalar( 1.0f / static_cast<float>( polytope.vertexCount ) );
}
} // namespace

SatScene::SatScene()
    : m_Pairs( MakeSatPairs() )
{
	constexpr u32   kAcross  = 3;
	constexpr float kSpacing = 2.6f;
	constexpr float kHeight  = 1.5f;

	LabSetup& setup     = AddSetup( GetName(), "Each way that two boxes touch has its own number of points." );
	setup.view.distance = 8.5f;
	setup.view.yaw      = 15.0f;
	setup.view.pitch    = -15.0f;
	SetHelp( "Click a pair and turn on Details to see its search. Each direction flattens both boxes onto a line, with their overlap in "
	         "red or the gap in green. The first gap has them apart and ends the search. Without one, the least overlap gives the "
	         "normal, and its face cuts the other box's, in orange, down to the contact points. Faces win near ties." );

	for( u32 i = 0; i < m_Pairs.size(); ++i )
	{
		const SatPair& pair = m_Pairs[i];

		// Note: The second row has the ones with an edge, and is also centered
		const u32   row    = i / kAcross;
		const u32   inRow  = Min( static_cast<u32>( m_Pairs.size() ) - row * kAcross, kAcross );
		const float middle = static_cast<float>( inRow - 1 ) * 0.5f;
		const Vec3  place( ( static_cast<float>( i % kAcross ) - middle ) * kSpacing, row == 0 ? kHeight : -kHeight, 0.0f );

		const u32 first               = AddHandle( pair.name, place );
		GetHandle( first ).transform  = ScaledTransform( RigidTransform( place, pair.firstRotation ), pair.firstHalfSize * Scalar( 2.0f ) );
		const u32             second  = AddHandle( pair.name, place );
		const ScaledTransform closest = ScaledTransform( RigidTransform( place + pair.secondPose.position, pair.secondPose.rotation ), pair.secondHalfSize * Scalar( 2.0f ) );
		GetHandle( second ).transform = closest;

		// Note: Comes down from above, stays for a while and goes up again. Each pair is a bit later than the last one
		SetPath( second, [closest, delay = static_cast<float>( i ) * 0.4f]( float time ) {
			constexpr float kLift  = 0.4f;
			ScaledTransform lifted = closest;
			lifted.position.y += kLift * Clamp( 0.3f - cosf( time * 1.2f - delay ), 0.0f, 1.0f );
			return lifted;
		} );
	}
}

OrientedBox SatScene::MakeBox( u32 handle ) const
{
	const ScaledTransform& transform = GetHandles()[handle].transform;
	return BoxCollider( transform.scale * Scalar( 0.5f ) ).GetBox().Transformed( RigidTransform( transform ) );
}

void SatScene::DrawPair( u32 pair ) const
{
	constexpr float kNameHeight = 0.65f;
	constexpr float kLineHeight = 0.22f;

	const Polytope  first( MakeBox( pair * 2 ) );
	const Polytope  second( MakeBox( pair * 2 + 1 ) );
	LeastOverlap    overlap;
	ContactManifold manifold;
	const bool      bTouching = GetLeastOverlapSAT( first, second, overlap ) && GetContact_PolytopePolytope( first, second, manifold );

	// Note: The details draw the contact of the chosen pair in their own way
	if( bTouching && !( ShowsDetails() && pair == m_Pair ) )
	{
		manifold.Editor_DebugDraw();
	}
	if( !bTouching )
	{
		const BoxCollider    firstBox( GetHandles()[pair * 2].transform.scale * Scalar( 0.5f ) );
		const BoxCollider    secondBox( GetHandles()[pair * 2 + 1].transform.scale * Scalar( 0.5f ) );
		const RigidTransform firstPose( GetHandles()[pair * 2].transform );
		const RigidTransform secondPose( GetHandles()[pair * 2 + 1].transform );
		Gjk                  gjk( firstBox, firstPose, secondBox, secondPose );
		while( gjk.Step() )
		{
		}
		Vec3 onFirst;
		Vec3 onSecond;
		gjk.GetClosestPoints( onFirst, onSecond );
		DrawLabPoint( onFirst, Color::V_Green );
		DrawLabPoint( onSecond, Color::V_Green );
		debugDraw::DrawLine( onFirst, onSecond, Color::V_Green, false );
	}

	const u32         count = bTouching ? manifold.pointCount : 0;
	const std::string text  = count == 0 ? "apart" : std::to_string( count ) + ( count == 1 ? " point" : " points" );
	const Vec3        under = GetHandlePosition( pair * 2 ) - Vec3::V_Up * Scalar( kNameHeight );
	DrawLabText( under, m_Pairs[pair].name, Color::V_LightGray );
	DrawLabText( under - Vec3::V_Up * Scalar( kLineHeight ), text.c_str(), count == 0 ? Color::V_Green : Color::V_Yellow );
}

void SatScene::AddAxis( const Polytope& first, const Polytope& second, const Axis& axis, const Axis& opposite )
{
	Axis nearest     = axis;
	Axis farthest    = opposite;
	nearest.overlap  = first.GetReach( nearest.normal ) + second.GetReach( -nearest.normal );
	farthest.overlap = first.GetReach( farthest.normal ) + second.GetReach( -farthest.normal );
	m_Axes.push_back( farthest.overlap < nearest.overlap ? farthest : nearest );
}

void SatScene::FindAxes( const Polytope& first, const Polytope& second )
{
	m_Axes.clear();

	// Note: The faces of a box are in opposite pairs, so each step skips one
	for( u32 i = 0; i < first.faceCount; i += 2 )
	{
		AddAxis( first, second, { AxisSource::FirstFace, i, 0, first.faces[i].normal }, { AxisSource::FirstFace, i + 1, 0, first.faces[i + 1].normal } );
	}
	for( u32 i = 0; i < second.faceCount; i += 2 )
	{
		AddAxis( first, second, { AxisSource::SecondFace, 0, i, -second.faces[i].normal }, { AxisSource::SecondFace, 0, i + 1, -second.faces[i + 1].normal } );
	}
	for( u32 i = 0; i < first.directionCount; ++i )
	{
		for( u32 j = 0; j < second.directionCount; ++j )
		{
			const Vec3 across = Cross( first.directions[i], second.directions[j] );
			if( across.LengthSq() < eps_6 )
			{
				m_Axes.push_back( { AxisSource::Edges, i, j, Vec3::V_Up, 0.0f, true } );
				continue;
			}

			const Vec3 normal = Normalize( across );
			AddAxis( first, second, { AxisSource::Edges, i, j, normal }, { AxisSource::Edges, i, j, -normal } );
		}
	}
}

void SatScene::FindAnswer( const Polytope& first, const Polytope& second )
{
	LeastOverlap overlap;
	m_bApart = !GetLeastOverlapSAT( first, second, overlap );
	GetContact_PolytopePolytope( first, second, m_Manifold );

	for( u32 i = 0; i < m_Axes.size(); ++i )
	{
		const Axis& axis      = m_Axes[i];
		const bool  bGap      = !axis.bParallel && axis.overlap < 0.0f;
		const u32   perPair   = axis.source == AxisSource::Edges ? 1 : 2;
		const bool  bSameAxis = axis.source == overlap.source && axis.firstIndex / perPair == overlap.firstIndex / perPair && axis.secondIndex / perPair == overlap.secondIndex / perPair;
		if( m_bApart ? bGap : bSameAxis )
		{
			m_Answer = i;
			return;
		}
	}
}

void SatScene::DrawProjection( const Polytope& first, const Polytope& second, const Axis& axis ) const
{
	// Note: The line is drawn over the boxes, or to their right when the axis goes up
	constexpr float kUpCos = 0.7f;
	const float     up     = axis.normal.Dot( Vec3::V_Up );
	const Vec3      toward = up > kUpCos || up < -kUpCos ? Vec3::V_Right : Vec3::V_Up;
	const Vec3      side   = Normalize( toward - axis.normal * Scalar( toward.Dot( axis.normal ) ) );
	const Vec3      across = Cross( axis.normal, side );

	constexpr float kSpace   = 0.4f;
	const float     height   = Max( first.GetReach( side ), second.GetReach( side ) ) + kSpace;
	const float     depth    = ( GetCenter( first ) + GetCenter( second ) ).Dot( across ) * 0.5f;
	auto            getPoint = [&]( float along, float above ) { return axis.normal * Scalar( along ) + side * Scalar( height + above ) + across * Scalar( depth ); };

	auto drawBar = [&]( float from, float to, float bottom, float top, const Color& color ) {
		debugDraw::DrawTriangle( getPoint( from, bottom ), getPoint( to, bottom ), getPoint( to, top ), color, false );
		debugDraw::DrawTriangle( getPoint( from, bottom ), getPoint( to, top ), getPoint( from, top ), color, false );
	};

	constexpr float kBar       = 0.12f;
	constexpr float kSecondBar = 0.18f;
	auto            drawShape  = [&]( const Polytope& shape, float bottom, const Color& color ) {
		drawBar( -shape.GetReach( -axis.normal ), shape.GetReach( axis.normal ), bottom, bottom + kBar, color.WithAlpha( 0.6f ) );
		for( u32 side = 0; side < 2; ++side )
		{
			const Vec3 vertex = GetFarthestVertex( shape, side == 0 ? axis.normal : -axis.normal );
			debugDraw::DrawLine( vertex, getPoint( vertex.Dot( axis.normal ), bottom ), Color::V_Gray );
		}
	};
	drawShape( first, 0.0f, kFirstColor );
	drawShape( second, kSecondBar, kSecondColor );

	// Note: From where the second box starts to where the first one ends
	const Color color = axis.overlap < 0.0f ? Color::V_Green : Color::V_Red;
	drawBar( -second.GetReach( -axis.normal ), first.GetReach( axis.normal ), 0.0f, kSecondBar + kBar, color.WithAlpha( 0.6f ) );
}

void SatScene::DrawSource( const Polytope& first, const Polytope& second, const Axis& axis ) const
{
	switch( axis.source )
	{
	case AxisSource::FirstFace:
		DrawFace( first, first.faces[axis.firstIndex], Color::V_SkyBlue );
		break;
	case AxisSource::SecondFace:
		DrawFace( second, second.faces[axis.secondIndex], Color::V_SkyBlue );
		break;
	case AxisSource::Edges:
		DrawEdges( first, axis.firstIndex, Color::V_Cyan );
		DrawEdges( second, axis.secondIndex, Color::V_Cyan );
		break;
	}
}

void SatScene::DrawCut( const Polytope& first, const Polytope& second, const Axis& axis ) const
{
	if( axis.source != AxisSource::Edges )
	{
		const bool            bFirstIsReference = axis.source == AxisSource::FirstFace;
		const Polytope&       reference         = bFirstIsReference ? first : second;
		const Polytope&       incident          = bFirstIsReference ? second : first;
		const Polytope::Face& face              = reference.faces[bFirstIsReference ? axis.firstIndex : axis.secondIndex];
		DrawFace( incident, incident.faces[incident.GetFaceToward( -face.normal )], Color::V_Orange );

		// Note: The side planes that clip, drawn down from the corners of the face
		const float length = Max( axis.overlap, 0.2f );
		for( u32 i = 0; i < face.cornerCount; ++i )
		{
			const Vec3 from = reference.GetCorner( face, i );
			const Vec3 to   = reference.GetCorner( face, i + 1 );
			const Vec3 down = face.normal * Scalar( -length );
			debugDraw::DrawTriangle( from, to, to + down, Color::V_SkyBlue.WithAlpha( 0.15f ), false );
			debugDraw::DrawTriangle( from, to + down, from + down, Color::V_SkyBlue.WithAlpha( 0.15f ), false );
		}
	}
	m_Manifold.Editor_DebugDraw();
}

void SatScene::Update()
{
	for( u32 i = 0; i < GetHandles().size(); ++i )
	{
		const OrientedBox box   = MakeBox( i );
		const Color&      color = i % 2 == 0 ? kFirstColor : kSecondColor;
		debugDraw::DrawOrientedBox( box, color.WithAlpha( kLabFillAlpha ), true, true );
		debugDraw::DrawOrientedBox( box, color );
	}
	for( u32 i = 0; i < m_Pairs.size(); ++i )
	{
		DrawPair( i );
	}

	m_Pair = GetSelected() != kNoHandle ? GetSelected() / 2 : m_Pair;
	const Polytope first( MakeBox( m_Pair * 2 ) );
	const Polytope second( MakeBox( m_Pair * 2 + 1 ) );
	FindAxes( first, second );
	FindAnswer( first, second );
	m_Selected = m_bFollowAnswer ? m_Answer : m_Selected;
	if( !ShowsDetails() )
		return;

	const Axis& axis = m_Axes[m_Selected];
	DrawSource( first, second, axis );
	if( !axis.bParallel )
	{
		DrawProjection( first, second, axis );
	}
	if( m_bShowContact && !m_bApart && m_Selected == m_Answer )
	{
		DrawCut( first, second, axis );
	}
}

bool SatScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return Raycast( ray, MakeBox( handle ), outHit );
}

void SatScene::DrawDetails()
{
	ImGui::Text( "Pair: %s", m_Pairs[m_Pair].name );
	const u32 axisCount = static_cast<u32>( m_Axes.size() );
	if( ImGui::Button( "Previous" ) )
	{
		m_Selected      = ( m_Selected + axisCount - 1 ) % axisCount;
		m_bFollowAnswer = false;
	}
	ImGui::SameLine();
	if( ImGui::Button( "Next" ) )
	{
		m_Selected      = ( m_Selected + 1 ) % axisCount;
		m_bFollowAnswer = false;
	}
	ImGui::SameLine();
	ImGui::Checkbox( "Follow the answer", &m_bFollowAnswer );
	ImGui::Checkbox( "Contact points", &m_bShowContact );

	// Note: The faces and the edges of a box are in different orders
	constexpr const char* kFaceNames[]      = { "Z", "X", "Y" };
	constexpr const char* kDirectionNames[] = { "X", "Y", "Z" };
	for( u32 i = 0; i < axisCount; ++i )
	{
		const Axis& axis = m_Axes[i];
		std::string name;
		switch( axis.source )
		{
		case AxisSource::FirstFace:
			name = std::string( "First's face " ) + kFaceNames[axis.firstIndex / 2];
			break;
		case AxisSource::SecondFace:
			name = std::string( "Second's face " ) + kFaceNames[axis.secondIndex / 2];
			break;
		case AxisSource::Edges:
			name = std::string( "Edges " ) + kDirectionNames[axis.firstIndex] + " and " + kDirectionNames[axis.secondIndex];
			break;
		}

		// Note: The axes after the first gap are never tested
		const bool bSkipped = axis.bParallel || ( m_bApart && i > m_Answer );
		Color      color    = bSkipped ? Color::V_Gray : Color::V_LightGray;
		if( i == m_Answer )
		{
			color = m_bApart ? Color::V_Green : Color::V_Yellow;
		}

		ImGui::PushStyleColor( ImGuiCol_Text, ImVec4( color.r, color.g, color.b, 1.0f ) );
		ImGui::PushID( static_cast<int>( i ) );
		if( ImGui::Selectable( name.c_str(), i == m_Selected ) )
		{
			m_Selected      = i;
			m_bFollowAnswer = false;
		}
		ImGui::PopID();
		ImGui::SameLine( ImGui::GetFontSize() * 10.0f );
		if( axis.bParallel )
		{
			ImGui::TextUnformatted( "parallel" );
		}
		else
		{
			ImGui::Text( "%s %.3f", axis.overlap < 0.0f ? "gap" : "overlap", Max( axis.overlap, -axis.overlap ) );
		}
		ImGui::PopStyleColor();
	}

	DrawLabContactsText( m_bApart ? std::vector<ContactManifold>() : std::vector<ContactManifold>{ m_Manifold } );
}
