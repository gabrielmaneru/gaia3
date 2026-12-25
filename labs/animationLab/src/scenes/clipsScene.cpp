#include "clipsScene.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>

#include <imgui.h>

#include <math.h>
#include <string_view>

namespace
{
// Note: The speed that the feet of each clip are made for, in m/s
float GetGroundSpeed( std::string_view clip )
{
	if( clip == "walk" )
		return 1.4f;
	if( clip == "jog" )
		return 2.5f;
	if( clip == "run" )
		return 4.0f;

	return 0.0f;
}
} // namespace

ClipsScene::ClipsScene()
{
	LabSetup& clips     = AddSetup( "Clips", "The floor goes back at the speed of the clip, so a foot that slides is easy to see." );
	clips.view.target   = Vec3( 0.0f, 0.85f, 0.0f );
	clips.view.distance = 3.0f;
	clips.view.yaw      = 130.0f;
	clips.view.pitch    = -12.0f;
	clips.shadowSize    = 8.0f;
	SetHelp( "A clip moves the bones but not the entity, so the humanoid stays in place. The walk is made for 1.4 m/s, the jog for 2.5 and the run for 4." );
}

void ClipsScene::Build()
{
	Clear();
	AddFloor();
	m_Animation = AddHumanoid( "Humanoid", Vec3::V_Zero );
	m_Humanoid  = m_Animation->GetOwner();
	m_Animation->SetAnimation( m_Clip );
	m_Animation->SetLoopAnimation( m_bLoop );
	m_Animation->SetAnimationSpeed( m_Speed );

	// Note: Shows its first pose also while it is paused
	m_Animation->SetAnimationTime( 0.0 );
}

void ClipsScene::Clear()
{
	EntityScene::Clear();
	m_Humanoid  = nullptr;
	m_Animation = nullptr;
}

void ClipsScene::Update()
{
	DrawFloor();
	if( ShowsDetails() )
	{
		DrawBones( *m_Humanoid );
	}
}

void ClipsScene::DrawFloor() const
{
	constexpr float kSpacing = 0.5f;

	// Note: In one clip the floor moves by a whole number of lines, so it doesn't jump when the clip starts again
	const float speed   = GetGroundSpeed( m_Clip );
	const float stride  = speed * static_cast<float>( GetClipLength() );
	const float spacing = stride > 0.0f ? stride / Max( roundf( stride / kSpacing ), 1.0f ) : kSpacing;
	DrawFloorLines( spacing, speed * static_cast<float>( m_Animation->GetAnimationTime() ) );
}

const Model* ClipsScene::GetModel() const
{
	return m_Humanoid->GetComponent<ModelComponent>()->GetModel();
}

double ClipsScene::GetClipLength() const
{
	const Model*         model = GetModel();
	const AnimationClip* clip  = model != nullptr ? model->GetAnimationLib().FindClip( m_Clip ) : nullptr;
	return clip != nullptr ? clip->GetLength() : 0.0;
}

void ClipsScene::DrawWindow()
{
	const Model* model = GetModel();
	if( model == nullptr )
		return;

	const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
	for( const AnimationClip& clip : model->GetAnimationLib().clips )
	{
		// Note: Goes to the next line when it doesn't fit after the last one
		const ImGuiStyle& style = ImGui::GetStyle();
		const float       width = ImGui::GetFrameHeight() + style.ItemInnerSpacing.x + ImGui::CalcTextSize( clip.name.c_str() ).x;
		if( &clip != &model->GetAnimationLib().clips.front() && ImGui::GetItemRectMax().x + style.ItemSpacing.x + width <= right )
		{
			ImGui::SameLine();
		}
		if( ImGui::RadioButton( clip.name.c_str(), clip.name == m_Clip ) )
		{
			m_Clip = clip.name;
			m_Animation->SetAnimation( m_Clip );
			m_Animation->SetAnimationTime( 0.0 );
		}
	}

	float time = static_cast<float>( m_Animation->GetAnimationTime() );
	if( ImGui::SliderFloat( "Time", &time, 0.0f, static_cast<float>( GetClipLength() ), "%.2f s", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_Animation->SetAnimationTime( static_cast<double>( time ) );
	}
	if( ImGui::SliderFloat( "Speed", &m_Speed, -2.0f, 2.0f, "%.2f" ) )
	{
		m_Animation->SetAnimationSpeed( m_Speed );
	}
	ImGui::SetItemTooltip( "Below 0 it plays backwards" );
	if( ImGui::Checkbox( "Loop", &m_bLoop ) )
	{
		m_Animation->SetLoopAnimation( m_bLoop );
	}
	ImGui::SameLine();
	if( ImGui::Button( "Start again (F5)" ) )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void ClipsScene::DrawDetails()
{
	const Model* model = GetModel();
	if( model == nullptr )
		return;

	const double frameRate = model->GetAnimationLib().frameRate;
	ImGui::Text( "Frame %.1f of %.0f, at %.0f a second", m_Animation->GetAnimationTime() * frameRate, GetClipLength() * frameRate, frameRate );
	const float speed = GetGroundSpeed( m_Clip );
	if( speed > 0.0f )
	{
		ImGui::Text( "Its feet are made for %.1f m/s", speed );
	}
}
