#include "locomotionScene.h"

#include <app/components/animationComponent.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <chrono>
#include <math.h>
#include <string>

namespace
{
enum Setup : u32
{
	kOne,
	kCrowd
};

constexpr float kTopSpeed   = 5.0f;
constexpr float kLineSpace  = 0.5f;
constexpr int   kCrowdSide  = 10;
constexpr float kCrowdSpace = 1.2f;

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

	LabSetup& crowd     = AddSetup( "Crowd", "A hundred humanoids, from standing at one side to running at the other." );
	crowd.view.target   = Vec3( 0.0f, 0.5f, 0.0f );
	crowd.view.distance = 14.0f;
	crowd.view.yaw      = 160.0f;
	crowd.view.pitch    = -25.0f;
	crowd.shadowSize    = 18.0f;
	SetHelp( "All of them play the same clips at their own speed. The details show how long their poses take." );
}

void LocomotionScene::Build()
{
	Clear();
	AddFloor();
	if( GetSetup() == kCrowd )
	{
		BuildCrowd();
		return;
	}

	AnimationComponent* animation = AddHumanoid( "Humanoid", Vec3::V_Zero );
	m_Animations.push_back( animation );
	m_Speed = m_bChangesSpeed ? GetSpeedAt( 0.0f ) : m_Speed;
	animation->SetBlendValue( m_Speed );
	animation->SetBlendSpace( MakeSpace(), 0.0f );

	// Note: Shows its first pose also while it is paused
	animation->Update( 0.0f );
}

void LocomotionScene::BuildCrowd()
{
	constexpr float kMiddle = static_cast<float>( kCrowdSide - 1 ) * 0.5f;
	for( int i = 0; i < kCrowdSide * kCrowdSide; ++i )
	{
		const float         across    = static_cast<float>( i % kCrowdSide );
		const float         along     = static_cast<float>( i / kCrowdSide );
		AnimationComponent* animation = AddHumanoid( "Humanoid", Vec3( across - kMiddle, 0.0f, along - kMiddle ) * Scalar( kCrowdSpace ) );
		animation->SetBlendValue( kTopSpeed * across / static_cast<float>( kCrowdSide - 1 ) );
		animation->SetBlendSpace( MakeSpace(), 0.0f );

		// Note: Each one starts at another moment, or a column would move like a single one
		animation->Update( along * 0.37f );
		m_Animations.push_back( animation );
	}
}

void LocomotionScene::Clear()
{
	EntityScene::Clear();
	m_Time     = 0.0f;
	m_Distance = 0.0f;
	m_PoseTime = 0.0f;
	m_Animations.clear();
}

BlendSpace LocomotionScene::MakeSpace() const
{
	// Note: The walk also plays slower, as mixing it with standing from its own speed puts the feet into the ground
	BlendSpace space;
	space.points = { { "idle", 0.0f, 1.0f, false }, { "walk", 0.5f, 0.5f / 1.4f }, { "walk", 1.4f }, { "jog", 2.5f }, { "run", 4.0f } };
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
		for( AnimationComponent* animation : m_Animations )
		{
			animation->Update( 0.0f );
		}
		const float time = std::chrono::duration<float, std::milli>( Clock::now() - start ).count();

		// Note: Eased, or the number changes too fast to be read
		constexpr float kEase = 0.05f;
		m_PoseTime            = m_PoseTime > 0.0f ? m_PoseTime + ( time - m_PoseTime ) * kEase : time;
	}
	if( GetSetup() == kCrowd )
		return;

	// Note: The floor goes at the speed that the pose is made for, which takes a moment to follow the slider
	const float        frameTime = GetFrameTime();
	const BlendPlayer* player    = m_Animations[0]->GetCrossfade().GetBlendPlayer();
	m_Distance                   = fmodf( m_Distance + player->GetValue() * frameTime, kLineSpace );
	DrawFloorLines( kLineSpace, m_Distance );

	m_Time += frameTime;
	if( m_bChangesSpeed )
	{
		m_Speed = GetSpeedAt( m_Time );
	}
	m_Animations[0]->SetBlendValue( m_Speed );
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
	if( ImGui::Checkbox( "Feet in step", &m_bInStep ) )
	{
		constexpr float kFade = 0.3f;
		for( AnimationComponent* animation : m_Animations )
		{
			animation->SetBlendSpace( MakeSpace(), kFade );
		}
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
	ImGui::Text( "%zu %s in %.3f ms", m_Animations.size(), m_Animations.size() == 1 ? "pose" : "poses", m_PoseTime );
}

void LocomotionScene::DrawMix() const
{
	const BlendPlayer*    player = m_Animations[0]->GetCrossfade().GetBlendPlayer();
	const BlendSpace&     space  = player->GetSpace();
	const BlendSpace::Mix mix    = space.GetMix( player->GetValue() );
	ImGui::Text( "Mixed for %.2f m/s", player->GetValue() );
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
	const BlendPlayer* player = m_Animations[0]->GetCrossfade().GetBlendPlayer();
	const float        phase  = player->GetPhase();
	const float        width  = ImGui::GetContentRegionAvail().x * 0.7f;
	const float        height = ImGui::GetFrameHeight();
	const ImVec2       corner = ImGui::GetCursorScreenPos();
	ImDrawList*        list   = ImGui::GetWindowDrawList();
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
