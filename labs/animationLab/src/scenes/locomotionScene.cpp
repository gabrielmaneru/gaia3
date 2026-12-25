#include "locomotionScene.h"

#include <app/components/animationComponent.h>
#include <app/scene/entity.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/skeleton.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <chrono>
#include <math.h>
#include <stdio.h>
#include <string>

namespace
{
enum Setup : u32
{
	kOne,
	kLine
};

constexpr float kTopSpeed    = 5.0f;
constexpr float kLineSpace   = 0.5f;
constexpr int   kLineCount   = 10;
constexpr float kStripWidth  = 1.0f;
constexpr float kStripLength = 5.0f;

// Note: Stands for a moment, speeds up to the top, runs and slows down again
float GetSpeedAt( float time )
{
	constexpr float kPeriod = 20.0f;
	constexpr float kHold   = 0.1f;

	const float wave = 0.5f - 0.5f * cosf( 2.0f * kPi * time / kPeriod );
	return kTopSpeed * Ramp( wave, kHold, 1.0f - kHold );
}

ImU32 PackColor( const Color& color )
{
	return ImGui::ColorConvertFloat4ToU32( ImVec4( color.r, color.g, color.b, color.a ) );
}
} // namespace

LocomotionScene::LocomotionScene()
{
	LabSetup& one     = AddSetup( "One value", "The speed of the floor mixes standing, walking, jogging and running." );
	one.view.target   = Vec3( 0.0f, 0.85f, 0.0f );
	one.view.distance = 3.4f;
	one.view.yaw      = 110.0f;
	one.view.pitch    = -8.0f;
	one.shadowSize    = 8.0f;
	SetHelp( "Only the two nearest clips are mixed. Their steps are in time, and as long as the ground they have to cover." );

	LabSetup& line     = AddSetup( "Side by side", "Ten speeds at once, each one over floor that moves at its speed." );
	line.view.target   = Vec3( 0.0f, 0.5f, -0.3f );
	line.view.distance = 10.0f;
	line.view.yaw      = 170.0f;
	line.view.pitch    = -22.0f;
	line.shadowSize    = 18.0f;
	SetHelp( "Turn off Feet in step, and the ones that mix two clips turn orange when their feet go into the floor." );
}

void LocomotionScene::Build()
{
	Clear();
	AddFloor();
	FindFootPoints();
	if( GetSetup() == kLine )
	{
		constexpr float kSpacing = 1.35f;
		constexpr float kMiddle  = static_cast<float>( kLineCount - 1 ) * 0.5f;
		for( int i = 0; i < kLineCount; ++i )
		{
			AddWalker( ( kMiddle - static_cast<float>( i ) ) * kSpacing, 0.0f );
		}
		SetLineSpeeds();
	}
	else
	{
		m_Speed = m_bChangesSpeed ? GetSpeedAt( 0.0f ) : m_Speed;
		AddWalker( 0.0f, m_Speed );
	}

	PlaySpace();
}

void LocomotionScene::Clear()
{
	EntityScene::Clear();
	m_Time     = 0.0f;
	m_PoseTime = 0.0f;
	m_Walkers.clear();
	m_FootPoints.clear();
}

void LocomotionScene::AddWalker( float x, float speed )
{
	Walker walker;
	walker.animation = AddHumanoid( "Humanoid", Vec3( x, 0.0f, 0.0f ) );
	walker.animation->SetBlendValue( speed );
	walker.x = x;
	m_Walkers.push_back( walker );
}

void LocomotionScene::FindFootPoints()
{
	// Note: The model that is drawn doesn't keep which bone moves each vertex, so this reads the file again
	ModelSource source;
	if( !FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", source ) )
		return;

	for( const char* name : { "Foot.L", "Toes.L", "Foot.R", "Toes.R" } )
	{
		const u32      bone   = source.FindBone( name );
		const Matrix44 toBone = Inverse( source.GetBoneMatrix( bone ) );
		for( const ModelSource::Mesh& mesh : source.meshes )
		{
			for( size_t i = 0; i < mesh.geometry.weights.size(); ++i )
			{
				if( mesh.skin.bones[mesh.geometry.weights[i][0].bone].bone == bone )
				{
					m_FootPoints.push_back( { bone, TransformPoint( toBone, mesh.geometry.positions[i] ) } );
				}
			}
		}
	}
}

void LocomotionScene::PlaySpace()
{
	for( Walker& walker : m_Walkers )
	{
		// Note: At once, as a fade between feet in step and not puts them into the floor
		walker.animation->SetBlendSpace( MakeSpace(), 0.0f );
		walker.depth = 0.0f;

		// Note: Shows the pose also while it is paused
		walker.animation->Update( 0.0f );
	}
}

void LocomotionScene::SetLineSpeeds()
{
	for( size_t i = 0; i < m_Walkers.size(); ++i )
	{
		m_Walkers[i].animation->SetBlendValue( m_FastestSpeed * static_cast<float>( i ) / static_cast<float>( kLineCount - 1 ) );
	}
}

const BlendPlayer& LocomotionScene::GetPlayer( const Walker& walker ) const
{
	return *walker.animation->GetCrossfade().GetBlendPlayer();
}

float LocomotionScene::GetFootDepth( const Walker& walker ) const
{
	const Skeleton& skeleton = *walker.animation->GetOwner()->GetSkeleton();
	float           lowest   = 0.0f;
	for( const FootPoint& point : m_FootPoints )
	{
		lowest = Min( lowest, TransformPoint( skeleton.GetObjectMatrix( point.bone ), point.position ).y );
	}
	return -lowest;
}

void LocomotionScene::MoveWalker( Walker& walker, float frameTime ) const
{
	// Note: The floor goes at the speed that the pose is made for, which takes a moment to follow the slider
	walker.distance = fmodf( walker.distance + GetPlayer( walker ).GetValue() * frameTime, kLineSpace );

	// Note: The deepest of the last moments, as the feet only go in for a part of the step
	constexpr float kKeepsFor = 1.0f;
	const float     depth     = GetFootDepth( walker );
	walker.depthAge += frameTime;
	if( depth >= walker.depth || walker.depthAge > kKeepsFor )
	{
		walker.depth    = depth;
		walker.depthAge = 0.0f;
	}
}

void LocomotionScene::DrawTitle( const Walker& walker ) const
{
	// Note: In step no mix of walking, jogging and running reaches it
	constexpr float kTooDeep = 0.02f;

	const BlendPlayer&    player = GetPlayer( walker );
	const BlendSpace&     space  = player.GetSpace();
	const BlendSpace::Mix mix    = space.GetMix( player.GetValue() );
	const std::string&    first  = space.points[mix.first].clip;
	const std::string&    second = space.points[mix.second].clip;

	char text[96];
	if( first == second )
	{
		snprintf( text, sizeof( text ), "%.1f m/s\n%s", player.GetValue(), first.c_str() );
	}
	else
	{
		snprintf( text, sizeof( text ), "%.1f m/s\n%s %.0f%%\n%s %.0f%%", player.GetValue(), first.c_str(), ( 1.0f - mix.weight ) * 100.0f, second.c_str(), mix.weight * 100.0f );
	}

	std::string title    = text;
	const bool  bTooDeep = walker.depth > kTooDeep;
	if( bTooDeep )
	{
		snprintf( text, sizeof( text ), "\n%.0f cm deep", walker.depth * 100.0f );
		title += text;
	}
	DrawLabText( Vec3( walker.x, 0.0f, -kStripLength * 0.5f - 0.5f ), title.c_str(), bTooDeep ? Color::V_Orange : Color::V_White );
}

BlendSpace LocomotionScene::MakeSpace() const
{
	BlendSpace space = MakeSpeedSpace();
	for( BlendPoint& point : space.points )
	{
		point.bInStep = point.bInStep && m_bInStep;
	}
	return space;
}

void LocomotionScene::Update()
{
	using Clock = std::chrono::steady_clock;

	if( ShowsDetails() )
	{
		// Note: Without any time it gives the same poses again, so it doesn't change what is seen
		const Clock::time_point start = Clock::now();
		for( const Walker& walker : m_Walkers )
		{
			walker.animation->Update( 0.0f );
		}
		const float time = std::chrono::duration<float, std::milli>( Clock::now() - start ).count();

		// Note: Eased, or the number changes too fast to be read
		constexpr float kEase = 0.05f;
		m_PoseTime            = m_PoseTime > 0.0f ? m_PoseTime + ( time - m_PoseTime ) * kEase : time;
	}

	const float frameTime = GetFrameTime();
	for( Walker& walker : m_Walkers )
	{
		MoveWalker( walker, frameTime );
	}
	if( GetSetup() == kLine )
	{
		for( const Walker& walker : m_Walkers )
		{
			DrawFloorStrip( walker.x, kStripWidth, kStripLength, kLineSpace, walker.distance );
			DrawTitle( walker );
		}
		return;
	}

	DrawFloorLines( kLineSpace, m_Walkers[0].distance );
	m_Time += frameTime;
	if( m_bChangesSpeed )
	{
		m_Speed = GetSpeedAt( m_Time );
	}
	m_Walkers[0].animation->SetBlendValue( m_Speed );
}

void LocomotionScene::DrawWindow()
{
	if( GetSetup() == kOne )
	{
		if( ImGui::SliderFloat( "Speed", &m_Speed, 0.0f, kTopSpeed, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp ) )
		{
			m_bChangesSpeed = false;
		}
		if( ImGui::Checkbox( "Changes by itself", &m_bChangesSpeed ) )
		{
			m_Time = 0.0f;
		}
	}
	else
	{
		if( ImGui::SliderFloat( "Fastest", &m_FastestSpeed, 0.0f, kTopSpeed, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp ) )
		{
			SetLineSpeeds();
		}
		ImGui::SetItemTooltip( "The speed of the last one. The others are spread from 0 to it" );
	}
	if( ImGui::Checkbox( "Feet in step", &m_bInStep ) )
	{
		PlaySpace();
	}
	ImGui::SetItemTooltip( "Without it each clip plays in its own time, so a left step mixes with a right one" );
	if( ImGui::Button( "Start again (F5)" ) )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void LocomotionScene::DrawDetails()
{
	if( GetSetup() == kOne )
	{
		DrawMix();
		if( m_bInStep )
		{
			DrawPhase();
		}
	}
	ImGui::Text( "%zu %s in %.3f ms", m_Walkers.size(), m_Walkers.size() == 1 ? "pose" : "poses", m_PoseTime );
}

void LocomotionScene::DrawMix() const
{
	const BlendPlayer&    player = GetPlayer( m_Walkers[0] );
	const BlendSpace&     space  = player.GetSpace();
	const BlendSpace::Mix mix    = space.GetMix( player.GetValue() );
	ImGui::Text( "Mixed for %.2f m/s", player.GetValue() );
	for( const char* clip : { "idle", "walk", "jog", "run" } )
	{
		// Note: The walk is in two of the points
		float share = space.points[mix.first].clip == clip ? 1.0f - mix.weight : 0.0f;
		share += space.points[mix.second].clip == clip ? mix.weight : 0.0f;
		ImGui::ProgressBar( share, ImVec2( ImGui::GetContentRegionAvail().x * 0.7f, 0.0f ), "" );
		ImGui::SameLine();
		ImGui::Text( "%-4s %3.0f%%", clip, share * 100.0f );
	}
}

void LocomotionScene::DrawPhase() const
{
	const float  phase  = GetPlayer( m_Walkers[0] ).GetPhase();
	const float  width  = ImGui::GetContentRegionAvail().x * 0.7f;
	const float  height = ImGui::GetFrameHeight();
	const ImVec2 corner = ImGui::GetCursorScreenPos();
	ImDrawList*  list   = ImGui::GetWindowDrawList();
	list->AddRectFilled( corner, ImVec2( corner.x + width, corner.y + height ), ImGui::GetColorU32( ImGuiCol_FrameBg ) );

	// Note: Where each foot lands
	const float padding = ImGui::GetStyle().FramePadding.y;
	for( const float lands : { 0.0f, 0.5f } )
	{
		const float x = corner.x + lands * width;
		list->AddLine( ImVec2( x, corner.y ), ImVec2( x, corner.y + height ), PackColor( Color::V_Gray ) );
		list->AddText( ImVec2( x + padding, corner.y + padding ), PackColor( Color::V_Gray ), lands == 0.0f ? "left" : "right" );
	}
	const float x = corner.x + phase * width;
	list->AddLine( ImVec2( x, corner.y ), ImVec2( x, corner.y + height ), PackColor( Color::V_Orange ), 3.0f );
	ImGui::Dummy( ImVec2( width, height ) );
	ImGui::SetItemTooltip( "The phase that the clips share, and where each foot lands" );
	ImGui::SameLine();
	ImGui::TextUnformatted( "step" );
}
