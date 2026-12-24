#include "gjkScene.h"

#include "labColliders.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>
#include <core/math/rigidTransform.h>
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

// Note: The Minkowski difference is drawn around this point, next to the shapes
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
	// Note: Draws the point of the difference and the point of each shape that made it
	DrawLabPoint( kOrigin + point.position, Color::V_Cyan );
	DrawLabPoint( point.onFirst, Color::V_Cyan );
	DrawLabPoint( point.onSecond, Color::V_Cyan );
}

// Note: The nearest point to the origin, and the points of the shapes that made it
void DrawGap( const Gjk& gjk )
{
	Vec3 onFirst;
	Vec3 onSecond;
	gjk.GetClosestPoints( onFirst, onSecond );
	debugDraw::DrawLine( kOrigin, kOrigin + gjk.GetSimplex().GetNearest(), Color::V_Green, false );
	debugDraw::DrawLine( onFirst, onSecond, Color::V_Green, false );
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
	if( !gjk.IsOverlapping() )
	{
		DrawGap( gjk );
	}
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

// Note: The corners in the world. For a round shape they are the ones of its middle, and for a cylinder they go around its caps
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
	LabSetup& setup     = AddSetup( GetName(), "The shapes touch when the origin, in yellow, is inside their difference, on the right." );
	setup.view.target   = Vec3( 1.2f, 0.0f, 0.0f );
	setup.view.distance = 9.0f;
	SetHelp( "The difference is every point of the first shape minus every point of the second. In Details, GJK moves up to four of its points, "
	         "in cyan, to the origin. When it ends around it, EPA grows from them, in orange, until its nearest face is one of the "
	         "difference's, which has the normal and the depth. What each shape rests on along that normal, in blue and orange, is "
	         "then cut to where both are, which leaves the contact points." );

	m_First.handle  = AddHandle( "First", Vec3( -1.5f, -0.4f, 0.0f ) );
	m_Second.handle = AddHandle( "Second", Vec3( -1.1f, 0.4f, 0.2f ) );
	m_First.choice  = kFirstModelChoice;
	m_Second.choice = kFirstModelChoice + 1;

	GetHandle( m_First.handle ).transform.scale     = Vec3::V_One * Scalar( 1.6f );
	GetHandle( m_Second.handle ).transform.scale    = Vec3::V_One * Scalar( 1.6f );
	GetHandle( m_Second.handle ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) );

	// Note: Goes around the first one, closer and farther
	SetPath( m_Second.handle, [center = GetHandlePosition( m_First.handle ), scale = GetHandles()[m_Second.handle].transform.scale]( float time ) {
		const float distance = 1.55f + 0.45f * cosf( time * 0.9f );
		const Vec3  place    = center + Vec3( cosf( time * 0.5f ), sinf( time * 0.5f ), 0.3f * sinf( time * 0.8f ) ) * Scalar( distance );
		return ScaledTransform( RigidTransform( place, GetQuatFromEuler( Vec3( time * 15.0f, time * 30.0f, 0.0f ) ) ), scale );
	} );

	// Note: Made here too, as the window is drawn before the first update
	UpdateCollider( m_First );
	UpdateCollider( m_Second );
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

void GjkScene::DrawResult( const Gjk& gjk ) const
{
	if( !gjk.IsOverlapping() )
	{
		DrawGap( gjk );
	}
	else if( m_bPenetrate )
	{
		debugDraw::DrawLine( kOrigin, kOrigin + m_Penetration.normal * Scalar( m_Penetration.depth ), Color::V_Red, false );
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

	// Note: For two round shapes the difference of their middles is flat, without edges
	const bool       bTouching = !m_Manifolds.empty();
	const Matrix44   place     = MakeTranslation( kOrigin );
	const Color&     color     = bTouching ? Color::V_Red : Color::V_Gray;
	const ConvexHull hull( points );
	debugDraw::DrawConvexHull( hull, place, color.WithAlpha( kLabFillAlpha ), true, true );
	debugDraw::DrawConvexHull( hull, place, color );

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

	// Note: When the middles of two round shapes cross, they have no volume for EPA to grow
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

	DrawDifference( first, firstPose, second, secondPose );
	if( !ShowsDetails() )
	{
		DrawResult( gjk );
		return;
	}

	// Note: Runs again, but only up to the selected step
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

	m_Manifolds.clear();
	AddContacts( *m_First.collider, m_First.pose, *m_Second.collider, m_Second.pose, m_Manifolds );
	for( ContactManifold& manifold : m_Manifolds )
	{
		manifold = manifold.Transformed( m_First.pose );
	}
	const Vec3 normal = m_Manifolds.empty() ? Vec3::V_Zero : m_Manifolds[0].normal;
	FindRestingPoints( m_First, normal );
	FindRestingPoints( m_Second, -normal );
	if( !m_First.collider->IsEmpty() && !m_Second.collider->IsEmpty() )
	{
		Run( *m_First.collider, m_First.pose, *m_Second.collider, m_Second.pose );
	}

	const bool bLastStep = m_Selected + 1 == m_Steps.size();
	if( ShowsDetails() && m_bShowRestingPoints && bLastStep )
	{
		DrawRestingPoints( m_First.restingPoints, kFirstRestingColor );
		DrawRestingPoints( m_Second.restingPoints, kSecondRestingColor );
	}
	if( !ShowsDetails() || ( m_bShowContacts && bLastStep ) )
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
}

void GjkScene::DrawDetails()
{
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
