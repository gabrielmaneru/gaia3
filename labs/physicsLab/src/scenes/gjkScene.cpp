#include "gjkScene.h"

#include "labColliders.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/contacts/restingPoints.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/shapes/collisionHull.h>

#include <imgui.h>

#include <math.h>
#include <string>
#include <utility>

namespace
{
const Color kFirstColor  = Color::V_LightBlue;
const Color kSecondColor = Color::V_White;

const Color kFirstRestingColor  = Color::V_SkyBlue;
const Color kSecondRestingColor = Color::V_Orange;

// Note: Where the difference's origin is drawn, beside the shapes
const Vec3 kOrigin = Vec3( 2.5f, 1.0f, 0.0f );

constexpr int kFirstModelChoice = 4;

void DrawFace( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, float alpha )
{
	debugDraw::DrawTriangle( kOrigin + a, kOrigin + b, kOrigin + c, color.WithAlpha( alpha ), false );
	debugDraw::DrawLine( kOrigin + a, kOrigin + b, color, false );
	debugDraw::DrawLine( kOrigin + b, kOrigin + c, color, false );
	debugDraw::DrawLine( kOrigin + c, kOrigin + a, color, false );
}

void DrawPoint( const DifferencePoint& point )
{
	// Note: And the two it is made of
	DrawLabPoint( kOrigin + point.position, Color::V_Cyan );
	DrawLabPoint( point.onFirst, Color::V_Cyan );
	DrawLabPoint( point.onSecond, Color::V_Cyan );
}

void DrawGjk( const Gjk& gjk )
{
	const Simplex& simplex = gjk.GetSimplex();
	for( u32 i = 0; i < simplex.count; ++i )
	{
		DrawPoint( simplex.points[i] );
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

void DrawEpa( const Epa& epa )
{
	const std::vector<DifferencePoint>& points = epa.GetPoints();
	for( const Epa::Face& face : epa.GetFaces() )
	{
		DrawFace( points[face.points[0]].position, points[face.points[1]].position, points[face.points[2]].position, Color::V_Orange, 0.05f );
	}

	const Epa::Face& nearest = epa.GetNearestFace();
	DrawFace( points[nearest.points[0]].position, points[nearest.points[1]].position, points[nearest.points[2]].position, Color::V_Red, 0.5f );
	debugDraw::DrawLine( kOrigin, kOrigin + nearest.normal * Scalar( nearest.distance ), Color::V_Red, false );
	DrawPoint( points.back() );
}

void DrawRestingPoints( const ShapeFace& points, const Color& color )
{
	for( u64 i = 0; i < points.corners.size(); ++i )
	{
		DrawLabPoint( points.GetCorner( i ), color );
		debugDraw::DrawLine( points.GetCorner( i ), points.GetCorner( i + 1 ), color, false );
	}
	for( u64 i = 2; i < points.corners.size(); ++i )
	{
		debugDraw::DrawTriangle( points.GetCorner( 0 ), points.GetCorner( i - 1 ), points.GetCorner( i ), color.WithAlpha( 0.3f ), false );
	}
}

void DrawRestingPointsText( const char* name, const ShapeFace& points, const Color& color )
{
	const u64   count = points.corners.size();
	std::string text  = std::string( name ) + " rests on " + std::to_string( count ) + ( count == 1 ? " point, feature" : " points, features" );
	for( const SupportPointInfo& corner : points.corners )
	{
		text += " " + std::to_string( corner.feature );
	}

	ImGui::PushStyleColor( ImGuiCol_Text, ImVec4( color.r, color.g, color.b, 1.0f ) );
	ImGui::TextWrapped( "%s", text.c_str() );
	ImGui::PopStyleColor();
}

// Note: In the world, a round one's are its middle's and a cylinder's are around its caps
std::vector<Vec3> GetCorners( const Collider& collider, const RigidTransform& pose )
{
	if( collider.GetType() == ColliderType::Box )
	{
		const Polytope box( static_cast<const BoxCollider&>( collider ).GetBox().Transformed( pose ) );
		return std::vector<Vec3>( box.vertices, box.vertices + box.vertexCount );
	}
	if( collider.GetType() == ColliderType::Hull )
	{
		std::vector<Vec3> corners = static_cast<const HullCollider&>( collider ).GetHull()->GetHull().GetCorners();
		for( Vec3& corner : corners )
		{
			corner = TransformPoint( pose, corner );
		}
		return corners;
	}
	if( collider.GetType() == ColliderType::Cylinder )
	{
		constexpr int kSides = 16;

		const Cylinder cylinder = static_cast<const CylinderCollider&>( collider ).GetCylinder().Transformed( pose );
		const Quat&    rotation = pose.rotation;

		std::vector<Vec3> corners;
		for( int i = 0; i < kSides; ++i )
		{
			const Vec3 outward = rotation.Rotate( GetQuatFromEuler( Vec3( 0.0f, 360.0f / kSides * static_cast<float>( i ), 0.0f ) ).Rotate( Vec3::V_Right ) );
			corners.push_back( cylinder.segment.a + outward * Scalar( cylinder.radius ) );
			corners.push_back( cylinder.segment.b + outward * Scalar( cylinder.radius ) );
		}
		return corners;
	}
	const Segment middle = MakeRoundCapsule( collider ).Transformed( pose ).segment;
	return { middle.a, middle.b };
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

	// Note: The window is drawn before the first update
	UpdateCollider( m_First );
	UpdateCollider( m_Second );
}

const char* GjkScene::GetDescription() const
{
	return "On the right, every point of the first shape minus every point of the second. The shapes overlap when the origin, "
	       "in yellow, is inside it. GJK moves up to four of its points, in cyan, to the origin. When it ends around it, EPA "
	       "grows from them, in orange, until its nearest face is one of the difference's, which has the normal and the depth. What each shape rests on "
	       "along that normal, in blue and orange, is then cut to where both are, which leaves the contact points.";
}

void GjkScene::UpdateCollider( Side& side )
{
	const ScaledTransform& transform = GetHandles()[side.handle].transform;
	if( side.choice < kFirstModelChoice )
	{
		constexpr ColliderType kTypes[] = { ColliderType::Box, ColliderType::Sphere, ColliderType::Capsule, ColliderType::Cylinder };
		side.collider                   = MakeLabCollider( kTypes[side.choice], transform.scale );
	}
	else
	{
		constexpr LabModel kModels[] = { LabModel::Teapot, LabModel::Suzanne, LabModel::Bunny, LabModel::Dragon };
		side.collider                = MakeLabHull( kModels[side.choice - kFirstModelChoice], transform.scale );
	}
	side.pose = RigidTransform( transform );
}

void GjkScene::FindRestingPoints( Side& side, const Vec3& normal ) const
{
	side.restingPoints = ShapeFace();
	if( m_Manifolds.empty() )
		return;

	GetRestingPoints( *side.collider, side.pose, normal, side.restingPoints );
	for( SupportPointInfo& corner : side.restingPoints.corners )
	{
		corner.point += normal * Scalar( side.collider->GetRadius() );
	}
}

void GjkScene::DrawDifference( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose ) const
{
	std::vector<Vec3> points;
	for( const Vec3& onFirst : GetCorners( first, firstPose ) )
	{
		for( const Vec3& onSecond : GetCorners( second, secondPose ) )
		{
			points.push_back( onFirst - onSecond );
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

void GjkScene::Run( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose )
{
	m_Steps.clear();
	m_Radius = first.GetRadius() + second.GetRadius();

	Gjk gjk( first, firstPose, second, secondPose );
	do
	{
		m_Steps.push_back( { gjk.GetSimplex().count, gjk.GetSimplex().GetNearest().Length(), false } );
	} while( gjk.Step() );
	m_Distance = gjk.GetSimplex().GetNearest().Length();

	// Note: Two round shapes whose middles cross have no volume for EPA to grow in
	const u32 gjkSteps = static_cast<u32>( m_Steps.size() );
	m_bPenetrate       = gjk.IsOverlapping() && ( first.GetRadius() == 0.0f || second.GetRadius() == 0.0f );
	if( m_bPenetrate )
	{
		Epa epa( first, firstPose, second, secondPose, gjk.GetSimplex() );
		do
		{
			m_Steps.push_back( { static_cast<u32>( epa.GetFaces().size() ), epa.GetNearestFace().distance, true } );
		} while( epa.Step() );
		m_Penetration = epa.GetPenetration();
	}

	const u32 lastStep = static_cast<u32>( m_Steps.size() ) - 1;
	m_Selected         = m_bFollowEnd || m_Selected > lastStep ? lastStep : m_Selected;

	// Note: Again up to the selected one
	DrawDifference( first, firstPose, second, secondPose );
	Gjk shown( first, firstPose, second, secondPose );
	for( u32 i = 0; i < m_Selected && shown.Step(); ++i )
	{
	}
	if( !m_Steps[m_Selected].bEpa )
	{
		DrawGjk( shown );
		return;
	}

	Epa epa( first, firstPose, second, secondPose, gjk.GetSimplex() );
	for( u32 i = gjkSteps; i < m_Selected; ++i )
	{
		epa.Step();
	}
	DrawEpa( epa );
}

void GjkScene::Update()
{
	UpdateCollider( m_First );
	UpdateCollider( m_Second );
	DrawLabCollider( *m_First.collider, m_First.pose, kFirstColor );
	DrawLabCollider( *m_Second.collider, m_Second.pose, kSecondColor );

	if( !m_First.collider->IsEmpty() && !m_Second.collider->IsEmpty() )
	{
		Run( *m_First.collider, m_First.pose, *m_Second.collider, m_Second.pose );
	}

	m_Manifolds.clear();
	AddContacts( *m_First.collider, m_First.pose, *m_Second.collider, m_Second.pose, m_Manifolds );
	for( ContactManifold& manifold : m_Manifolds )
	{
		manifold = manifold.Transformed( m_First.pose );
	}
	const Vec3 normal = m_Manifolds.empty() ? Vec3::V_Zero : m_Manifolds[0].normal;
	FindRestingPoints( m_First, normal );
	FindRestingPoints( m_Second, -normal );

	const bool bLastStep = m_Selected + 1 == m_Steps.size();
	if( m_bShowRestingPoints && bLastStep )
	{
		DrawRestingPoints( m_First.restingPoints, kFirstRestingColor );
		DrawRestingPoints( m_Second.restingPoints, kSecondRestingColor );
	}
	if( m_bShowContacts && bLastStep )
	{
		for( const ContactManifold& manifold : m_Manifolds )
		{
			manifold.Editor_DebugDraw();
		}
	}
}

bool GjkScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	const Side& side = handle == m_First.handle ? m_First : m_Second;
	return RaycastLabCollider( *side.collider, side.pose, ray, outHit );
}

void GjkScene::DrawWindow()
{
	constexpr const char* kChoices = "Box\0Sphere\0Capsule\0Cylinder\0Teapot\0Suzanne\0Stanford bunny\0Stanford dragon\0";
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
	ImGui::Checkbox( "Resting points", &m_bShowRestingPoints );
	ImGui::SameLine();
	ImGui::Checkbox( "Contact points", &m_bShowContacts );

	for( u32 i = 0; i < stepCount; ++i )
	{
		const Step&       step   = m_Steps[i];
		const std::string count  = std::to_string( step.count );
		const std::string points = step.count == 1 ? " point" : " points";
		const std::string name   = step.bEpa ? "EPA, " + count + " faces" : "GJK, " + count + points;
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

	if( m_First.collider->GetType() == ColliderType::Box && m_Second.collider->GetType() == ColliderType::Box )
	{
		const BoxCollider& first  = static_cast<const BoxCollider&>( *m_First.collider );
		const BoxCollider& second = static_cast<const BoxCollider&>( *m_Second.collider );
		LeastOverlap       overlap;
		const bool         bTouching = GetLeastOverlapSAT( Polytope( first.GetBox().Transformed( m_First.pose ) ), Polytope( second.GetBox().Transformed( m_Second.pose ) ), overlap );
		bTouching ? ImGui::Text( "SAT normal %.3f %.3f %.3f, %.3f deep", overlap.normal.x, overlap.normal.y, overlap.normal.z, overlap.depth ) : ImGui::TextUnformatted( "SAT says apart" );
	}
	if( !m_Manifolds.empty() )
	{
		DrawRestingPointsText( "First", m_First.restingPoints, kFirstRestingColor );
		DrawRestingPointsText( "Second", m_Second.restingPoints, kSecondRestingColor );
	}
	DrawLabContactsText( m_Manifolds );
}
