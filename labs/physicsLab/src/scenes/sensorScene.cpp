#include "sensorScene.h"

#include "labEntities.h"

#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/physicsActor.h>
#include <core/utils/color.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <chrono>
#include <utility>

namespace
{
// Note: The zone and the sphere are one at each side of the scanner
const Sphere kSphere = Sphere( Vec3( -2.9f, 0.0f, 0.0f ), 1.9f );

const Vec3 kZoneCenter   = Vec3( 3.4f, 0.0f, 0.0f );
const Vec3 kZoneHalfSize = Vec3( 1.2f, 2.2f, 2.2f );

using Clock = std::chrono::steady_clock;

float GetPassedTime( const Clock::time_point& start )
{
	return std::chrono::duration<float, std::milli>( Clock::now() - start ).count();
}

// Note: How many of the actors aren't in others
int CountMissing( const std::vector<const PhysicsActor*>& actors, const std::vector<const PhysicsActor*>& others )
{
	int count = 0;
	for( const PhysicsActor* actor : actors )
	{
		count += Contains( others, actor ) ? 0 : 1;
	}
	return count;
}
} // namespace

SensorScene::SensorScene()
{
	LabSetup& setup     = AddSetup( GetName(), "Three ways to ask what is around.\nGreen: rays that find the surfaces they hit.\nOrange: a collider that detects what enters it.\nRed: an overlap that finds what is inside a sphere." );
	setup.view.distance = 14.0f;
	SetHelp( "Each ray of the scanner leaves a point where it hits, for one turn. The zone is in the world like any other "
	         "body, but detects the others instead of pushing them. The sphere isn't in the world: every frame asks which bodies one there overlaps." );

	m_Start                             = AddHandle( "Start", Vec3( -5.0f, 1.5f, 3.0f ) );
	m_End                               = AddHandle( "End", Vec3( 5.0f, -0.5f, 2.0f ) );
	GetHandle( m_Start ).bOnlyInDetails = true;
	GetHandle( m_End ).bOnlyInDetails   = true;
}

void SensorScene::Build()
{
	constexpr float kScannerSize = 0.4f;

	Clear();
	Keep( AddLabBox( Vec3::V_One * Scalar( kScannerSize ), RigidTransform(), BodyType::Static ) );
	AddDrifting( m_Count );

	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	unique<Collider> collider = new_unique<BoxCollider>( kZoneHalfSize );
	collider->SetCollisionFlags( flags );

	m_Zone = GetWorld().CreateActor();
	m_Zone->SetBodyType( BodyType::Static );
	m_Zone->SetCollider( std::move( collider ) );
	m_Zone->SetInterpolatedPose( RigidTransform( kZoneCenter, Quat::V_Identity ) );
}

void SensorScene::Clear()
{
	if( m_Zone != nullptr )
	{
		GetWorld().DestroyActor( m_Zone );
		m_Zone = nullptr;
	}
	m_InZone.clear();
	m_InSphere.clear();
	m_Points.clear();
	m_Angle        = 0.0f;
	m_EnteredCount = 0;
	m_LeftCount    = 0;
	m_bHit         = false;
	EntityScene::Clear();
}

void SensorScene::UpdateScanner()
{
	constexpr float kSpeed   = 180.0f;
	constexpr float kStep    = 1.0f;
	constexpr int   kRows    = 32;
	constexpr float kHighest = 60.0f;
	constexpr float kReach   = 7.0f;

	// Note: The scanner itself is also a body
	QueryFilter filter;
	filter.ignored = m_Entities[0]->GetActor();

	const auto  start = Clock::now();
	const float end   = m_Angle + GetFrameTime() * kSpeed;
	m_RayCount        = 0;
	for( ; m_Angle < end; m_Angle += kStep )
	{
		for( int row = 0; row < kRows; ++row )
		{
			const float pitch     = kHighest * ( 2.0f * static_cast<float>( row ) / static_cast<float>( kRows - 1 ) - 1.0f );
			const Vec3  direction = GetQuatFromEuler( Vec3( pitch, m_Angle, 0.0f ) ).Rotate( Vec3::V_Front );
			QueryHit    hit;
			if( GetWorld().Raycast( Ray( Vec3::V_Zero, direction ), kReach, hit, filter ) )
			{
				m_Points.push_back( { hit, m_Angle } );
			}
			++m_RayCount;
		}
	}
	m_ScanTime = GetPassedTime( start );

	while( !m_Points.empty() && m_Points.front().angle < m_Angle - 360.0f )
	{
		m_Points.pop_front();
	}

	// Note: Each point is a short line out of the surface, fainter the older it is
	constexpr float kLength = 0.12f;
	for( const ScanPoint& point : m_Points )
	{
		const float alpha = 1.0f - ( m_Angle - point.angle ) / 360.0f;
		debugDraw::DrawLine( point.hit.point, point.hit.point + point.hit.normal * Scalar( kLength ), Color::V_Green.WithAlpha( alpha ) );
	}

	// Note: The plane that is being scanned
	constexpr float kPlaneAlpha = 0.12f;
	const Quat      turn        = GetQuatFromEuler( Vec3( 0.0f, m_Angle, 0.0f ) );
	const Vec3      top         = turn.Rotate( GetQuatFromEuler( Vec3( kHighest, 0.0f, 0.0f ) ).Rotate( Vec3::V_Front ) ) * Scalar( kReach );
	const Vec3      middle      = turn.Rotate( Vec3::V_Front ) * Scalar( kReach );
	const Vec3      bottom      = turn.Rotate( GetQuatFromEuler( Vec3( -kHighest, 0.0f, 0.0f ) ).Rotate( Vec3::V_Front ) ) * Scalar( kReach );
	debugDraw::DrawTriangle( Vec3::V_Zero, top, middle, Color::V_Green.WithAlpha( kPlaneAlpha ) );
	debugDraw::DrawTriangle( Vec3::V_Zero, middle, bottom, Color::V_Green.WithAlpha( kPlaneAlpha ) );
}

void SensorScene::UpdateZone()
{
	const std::vector<const PhysicsActor*> before = std::move( m_InZone );
	m_InZone.clear();
	for( const ActorPair& pair : GetWorld().GetDetectedPairs() )
	{
		m_InZone.push_back( pair.first == m_Zone ? pair.second : pair.first );
	}
	m_EnteredCount += CountMissing( m_InZone, before );
	m_LeftCount += CountMissing( before, m_InZone );

	const AxisAlignedBox box( kZoneCenter, kZoneHalfSize );
	debugDraw::DrawAxisAlignedBox( box, Color::V_Orange.WithAlpha( kLabFillAlpha ), true, true );
	debugDraw::DrawAxisAlignedBox( box, Color::V_Orange );
}

void SensorScene::UpdateSphere()
{
	const auto                       start  = Clock::now();
	const std::vector<PhysicsActor*> actors = GetWorld().Overlap( SphereCollider( kSphere.radius ), RigidTransform( kSphere.center, Quat::V_Identity ) );
	m_SphereTime                            = GetPassedTime( start );
	m_InSphere.assign( actors.begin(), actors.end() );

	debugDraw::DrawSphere( kSphere, Color::V_Red.WithAlpha( kLabFillAlpha ), true, true );
	debugDraw::DrawSphere( kSphere, Color::V_Red );
}

void SensorScene::UpdateRay()
{
	const Vec3 from      = GetHandlePosition( m_Start );
	const Vec3 to        = GetHandlePosition( m_End );
	const Vec3 direction = NormalizeSafe( to - from, Vec3::V_Right );

	const auto start = Clock::now();
	m_bHit           = GetWorld().Raycast( Ray( from, direction ), ( to - from ).Length(), m_Hit );
	m_RayTime        = GetPassedTime( start );

	const Vec3 stop = m_bHit ? from + direction * Scalar( m_Hit.distance ) : to;
	debugDraw::DrawLine( from, stop, Color::V_White, false );
	if( m_bHit )
	{
		debugDraw::DrawLine( stop, to, Color::V_Gray, false );
		debugDraw::DrawRay( Ray( m_Hit.point, m_Hit.normal ), 0.7f, Color::V_Yellow, false );
		DrawLabPoint( m_Hit.point, Color::V_Yellow );
	}
}

void SensorScene::Update()
{
	UpdateRoom();
	UpdateScanner();
	UpdateZone();
	UpdateSphere();
	if( ShowsDetails() )
	{
		UpdateRay();
	}

	for( Entity* entity : m_Entities )
	{
		LabTint tint = Contains( m_InZone, entity->GetActor() ) ? LabTint::Orange : LabTint::None;
		if( Contains( m_InSphere, entity->GetActor() ) )
		{
			tint = LabTint::Red;
		}
		DrawLabEntity( *entity, GetLook(), tint );
	}
}

void SensorScene::DrawWindow()
{
	ImGui::SliderInt( "Bodies", &m_Count, 1, 200 );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		Build();
	}
	DrawPauseSettings();
}

void SensorScene::DrawDetails()
{
	ImGui::Text( "Scanner: %d rays in %.3f ms, %llu points", m_RayCount, m_ScanTime, m_Points.size() );
	ImGui::Text( "Zone: %llu inside, %d entered, %d left", m_InZone.size(), m_EnteredCount, m_LeftCount );
	ImGui::Text( "Sphere: %llu inside, in %.4f ms", m_InSphere.size(), m_SphereTime );

	ImGui::Separator();
	ImGui::TextUnformatted( "One ray, to move by its two ends" );
	if( m_bHit )
	{
		ImGui::Text( "Hit at %.3f, in %.4f ms", m_Hit.distance, m_RayTime );
		ImGui::Text( "Normal %.3f %.3f %.3f", m_Hit.normal.x, m_Hit.normal.y, m_Hit.normal.z );
	}
	else
	{
		ImGui::Text( "No hit, in %.4f ms", m_RayTime );
	}
}
