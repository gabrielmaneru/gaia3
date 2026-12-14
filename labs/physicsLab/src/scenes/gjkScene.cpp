#include "gjkScene.h"

#include "labColliders.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/matrixTransforms.h>
#include <math/shapes/convexHull.h>
#include <physics/contacts/contacts.h>
#include <physics/contacts/satContacts.h>
#include <physics/shapes/convexSolid.h>

#include <imgui.h>

#include <math.h>
#include <string>

namespace
{
const Color kFirstColor  = Color::V_LightBlue;
const Color kSecondColor = Color::V_White;

// Note: Where the difference's origin is drawn, beside the shapes
const Vec3 kOrigin = Vec3( 2.5f, 1.0f, 0.0f );

constexpr int kBoxChoice        = 0;
constexpr int kFirstModelChoice = 3;

void DrawFace( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, float alpha )
{
	debugDraw::DrawTriangle( kOrigin + a, kOrigin + b, kOrigin + c, color.WithAlpha( alpha ), false );
	debugDraw::DrawLine( kOrigin + a, kOrigin + b, color, false );
	debugDraw::DrawLine( kOrigin + b, kOrigin + c, color, false );
	debugDraw::DrawLine( kOrigin + c, kOrigin + a, color, false );
}
} // namespace

GjkScene::GjkScene()
{
	m_First.handle  = AddHandle( "First", Vec3( -1.5f, -0.4f, 0.0f ) );
	m_Second.handle = AddHandle( "Second", Vec3( -1.1f, 0.4f, 0.2f ) );
	m_First.choice  = kFirstModelChoice;
	m_Second.choice = kFirstModelChoice + 1;

	GetHandle( m_First.handle ).transform.scale     = Vec3::V_One * Scalar( 1.6f );
	GetHandle( m_Second.handle ).transform.scale    = Vec3::V_One * Scalar( 1.6f );
	GetHandle( m_Second.handle ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) );
}

const char* GjkScene::GetDescription() const
{
	return "On the right, every point of the first shape minus every point of the second. The shapes overlap when the origin, "
	       "in yellow, is inside it. GJK moves up to four of its points, in cyan, to the origin. When it ends around it, EPA "
	       "grows from them, in orange, until its nearest face is one of the difference's, which has the normal and the depth.";
}

ColliderShape GjkScene::MakeShape( int choice, const Vec3& scale )
{
	constexpr ColliderType kTypes[] = { ColliderType::Box, ColliderType::Sphere, ColliderType::Capsule };
	if( choice < kFirstModelChoice )
		return MakeLabCollider( kTypes[choice], scale );

	constexpr LabModel kModels[] = { LabModel::Teapot, LabModel::Suzanne, LabModel::Bunny, LabModel::Dragon };
	return MakeLabHull( kModels[choice - kFirstModelChoice], scale );
}

RigidTransform GjkScene::GetPose( const Side& side ) const
{
	return RigidTransform( GetHandles()[side.handle].transform ) * side.shape.GetLocalPose();
}

void GjkScene::DrawPoint( const DifferencePoint& point, const ConvexSolid& first, const ConvexSolid& second ) const
{
	// Note: And the two corners it is made of
	DrawLabPoint( kOrigin + point.position, Color::V_Cyan );
	DrawLabPoint( first.GetCorners().GetCorner( point.first ), Color::V_Cyan );
	DrawLabPoint( second.GetCorners().GetCorner( point.second ), Color::V_Cyan );
}

void GjkScene::DrawDifference( const ConvexSolid& first, const ConvexSolid& second ) const
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < first.GetCorners().cornerCount; ++i )
	{
		for( u32 j = 0; j < second.GetCorners().cornerCount; ++j )
		{
			points.push_back( DifferencePoint::Make( first.GetCorners(), second.GetCorners(), i, j ).position );
		}
	}

	// Note: Each edge once, from one of its two half-edges. Two round shapes' middles have none, as it is flat
	const ConvexHull    hull( points );
	const HalfEdgeMesh& mesh = hull.GetMesh();
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		if( i < mesh.GetHalfEdge( i ).twin )
		{
			debugDraw::DrawLine( kOrigin + mesh.GetCorner( mesh.GetHalfEdge( i ).corner ), kOrigin + mesh.GetCorner( mesh.GetEndCorner( i ) ), Color::V_Gray, false );
		}
	}

	DrawLabPoint( kOrigin, Color::V_Yellow );
	if( m_Radius > 0.0f )
	{
		debugDraw::DrawSphere( Sphere( kOrigin, m_Radius ), Color::V_Yellow, false );
	}
}

void GjkScene::DrawGjk( const Gjk& gjk, const ConvexSolid& first, const ConvexSolid& second ) const
{
	const Simplex& simplex = gjk.GetSimplex();
	for( u32 i = 0; i < simplex.count; ++i )
	{
		DrawPoint( simplex.points[i], first, second );
		for( u32 j = i + 1; j < simplex.count; ++j )
		{
			debugDraw::DrawLine( kOrigin + simplex.points[i].position, kOrigin + simplex.points[j].position, Color::V_Cyan, false );
		}
	}
	if( gjk.IsOverlapping() )
		return;

	// Note: What is left to the origin, and the points of the shapes it comes from
	Vec3 onFirst;
	Vec3 onSecond;
	gjk.GetClosestPoints( onFirst, onSecond );
	debugDraw::DrawLine( kOrigin, kOrigin + simplex.GetNearest(), Color::V_Green, false );
	debugDraw::DrawLine( onFirst, onSecond, Color::V_Green, false );
}

void GjkScene::DrawEpa( const Epa& epa, const ConvexSolid& first, const ConvexSolid& second ) const
{
	const std::vector<DifferencePoint>& points = epa.GetPoints();
	for( const Epa::Face& face : epa.GetFaces() )
	{
		DrawFace( points[face.points[0]].position, points[face.points[1]].position, points[face.points[2]].position, Color::V_Orange, 0.05f );
	}

	const Epa::Face& nearest = epa.GetNearestFace();
	DrawFace( points[nearest.points[0]].position, points[nearest.points[1]].position, points[nearest.points[2]].position, Color::V_Red, 0.5f );
	debugDraw::DrawLine( kOrigin, kOrigin + nearest.normal * Scalar( nearest.distance ), Color::V_Red, false );
	DrawPoint( points.back(), first, second );
}

void GjkScene::Run( const ConvexSolid& first, const ConvexSolid& second )
{
	m_Steps.clear();
	m_Radius = first.GetRadius() + second.GetRadius();

	Gjk gjk( first.GetCorners(), second.GetCorners() );
	do
	{
		m_Steps.push_back( { gjk.GetSimplex().count, gjk.GetSimplex().GetNearest().Length(), false } );
	} while( gjk.Step() );
	m_Distance = gjk.GetSimplex().GetNearest().Length();

	// Note: Two round shapes whose middles cross have no volume for EPA to grow in
	const u32 gjkSteps = static_cast<u32>( m_Steps.size() );
	m_bPenetrate       = gjk.IsOverlapping() && ( first.HasFaces() || second.HasFaces() );
	if( m_bPenetrate )
	{
		Epa epa( first.GetCorners(), second.GetCorners(), gjk.GetSimplex() );
		do
		{
			m_Steps.push_back( { static_cast<u32>( epa.GetFaces().size() ), epa.GetNearestFace().distance, true } );
		} while( epa.Step() );
		m_Penetration = epa.GetPenetration();
	}

	const u32 lastStep = static_cast<u32>( m_Steps.size() ) - 1;
	m_Selected         = m_bFollowEnd || m_Selected > lastStep ? lastStep : m_Selected;

	// Note: Again up to the selected one
	DrawDifference( first, second );
	Gjk shown( first.GetCorners(), second.GetCorners() );
	for( u32 i = 0; i < m_Selected && shown.Step(); ++i )
	{
	}
	if( !m_Steps[m_Selected].bEpa )
	{
		DrawGjk( shown, first, second );
		return;
	}

	Epa epa( first.GetCorners(), second.GetCorners(), gjk.GetSimplex() );
	for( u32 i = gjkSteps; i < m_Selected; ++i )
	{
		epa.Step();
	}
	DrawEpa( epa, first, second );
}

void GjkScene::Update()
{
	m_First.shape  = MakeShape( m_First.choice, GetHandles()[m_First.handle].transform.scale );
	m_Second.shape = MakeShape( m_Second.choice, GetHandles()[m_Second.handle].transform.scale );

	const RigidTransform firstPose  = GetPose( m_First );
	const RigidTransform secondPose = GetPose( m_Second );
	DrawLabCollider( m_First.shape, firstPose, kFirstColor );
	DrawLabCollider( m_Second.shape, secondPose, kSecondColor );

	const ShapeSolids firstSolids( m_First.shape, firstPose );
	const ShapeSolids secondSolids( m_Second.shape, secondPose );
	if( firstSolids.GetCount() > 0 && secondSolids.GetCount() > 0 )
	{
		Run( firstSolids.GetSolid( 0 ), secondSolids.GetSolid( 0 ) );
	}

	m_Manifolds.clear();
	AddContacts( m_First.shape, firstPose, m_Second.shape, secondPose, m_Manifolds );
	if( m_bShowContacts && m_Selected + 1 == m_Steps.size() )
	{
		for( const ContactManifold& manifold : m_Manifolds )
		{
			DrawLabContacts( manifold );
		}
	}
}

bool GjkScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	const Side& side = handle == m_First.handle ? m_First : m_Second;
	return RaycastLabCollider( side.shape, GetPose( side ), ray, outHit );
}

void GjkScene::DrawWindow()
{
	constexpr const char* kChoices = "Box\0Sphere\0Capsule\0Teapot\0Suzanne\0Stanford bunny\0Stanford dragon\0";
	ImGui::Combo( "First", &m_First.choice, kChoices );
	ImGui::Combo( "Second", &m_Second.choice, kChoices );

	const u32 stepCount = static_cast<u32>( m_Steps.size() );
	if( ImGui::Button( "Previous" ) )
	{
		m_Selected   = ( m_Selected + stepCount - 1 ) % stepCount;
		m_bFollowEnd = false;
	}
	ImGui::SameLine();
	if( ImGui::Button( "Next" ) )
	{
		m_Selected   = ( m_Selected + 1 ) % stepCount;
		m_bFollowEnd = false;
	}
	ImGui::SameLine();
	ImGui::Checkbox( "Follow the end", &m_bFollowEnd );
	ImGui::Checkbox( "Contact points", &m_bShowContacts );

	for( u32 i = 0; i < stepCount; ++i )
	{
		const Step&       step = m_Steps[i];
		const std::string name = std::string( step.bEpa ? "EPA, " : "GJK, " ) + std::to_string( step.count ) + ( step.bEpa ? " faces" : step.count == 1 ? " point"
		                                                                                                                                                : " points" );
		ImGui::PushID( static_cast<int>( i ) );
		if( ImGui::Selectable( name.c_str(), i == m_Selected ) )
		{
			m_Selected   = i;
			m_bFollowEnd = false;
		}
		ImGui::PopID();
		ImGui::SameLine( ImGui::GetFontSize() * 10.0f );
		ImGui::Text( "%.3f from the origin", fabsf( step.distance ) );
	}

	ImGui::Separator();
	if( m_bPenetrate )
	{
		ImGui::Text( "EPA normal %.3f %.3f %.3f, %.3f deep", m_Penetration.normal.x, m_Penetration.normal.y, m_Penetration.normal.z, m_Penetration.depth + m_Radius );
	}
	else
	{
		ImGui::Text( "Middles %.3f apart, radii %.3f", m_Distance, m_Radius );
	}

	if( m_First.choice == kBoxChoice && m_Second.choice == kBoxChoice )
	{
		LeastOverlap overlap;
		const bool   bTouching = GetLeastOverlapSAT( Polytope( m_First.shape.GetBox( GetPose( m_First ) ) ), Polytope( m_Second.shape.GetBox( GetPose( m_Second ) ) ), overlap );
		bTouching ? ImGui::Text( "SAT normal %.3f %.3f %.3f, %.3f deep", overlap.normal.x, overlap.normal.y, overlap.normal.z, overlap.depth ) : ImGui::TextUnformatted( "SAT says apart" );
	}
	DrawLabContactsText( m_Manifolds );
}
