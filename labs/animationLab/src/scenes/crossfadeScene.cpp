#include "crossfadeScene.h"

#include "labShapes.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/utils/color.h>

#include <imgui.h>

namespace
{
enum Setup : u32
{
	kCrossfade,
	kInterrupted
};

constexpr float kHumanoidX    = 0.75f;
constexpr float kGraphSeconds = 4.0f;

const Color& GetClipColor( u32 clip )
{
	return clip == 0 ? Color::V_Orange : Color::V_SkyBlue;
}

ImU32 PackColor( const Color& color )
{
	return ImGui::ColorConvertFloat4ToU32( ImVec4( color.r, color.g, color.b, color.a ) );
}
} // namespace

CrossfadeScene::CrossfadeScene()
{
	const auto setViewFn = []( LabSetup& setup ) {
		setup.view.target   = Vec3( 0.0f, 0.9f, 0.0f );
		setup.view.distance = 3.8f;
		setup.view.yaw      = 160.0f;
		setup.view.pitch    = -10.0f;
		setup.shadowSize    = 8.0f;
	};
	setViewFn( AddSetup( "Crossfade", "Both change clip at the same time, but only one fades to the new one." ) );
	SetHelp( "The old clip keeps playing while the new one covers it. The feet can go into the ground meanwhile, as the legs of the two clips aren't in step." );
	setViewFn( AddSetup( "Interrupted", "Both go back to the first clip in the middle of each fade, and only the one without it jumps." ) );
	SetHelp( "Every clip keeps playing until a newer one covers it, so there can be three at once." );
}

void CrossfadeScene::Build()
{
	Clear();

	constexpr float kFloorSize = 20.0f;
	Entity&         floor      = Keep( *App::GetSession().GetCurrentLevel()->CreateEntity( "Floor" ) );
	floor.SetScale( Vec3( kFloorSize, 1.0f, kFloorSize ) );
	const shared<ModelComponent> floorModel = floor.AddComponent<ModelComponent>();
	floorModel->SetModel( "plane" );
	floorModel->SetMaterialOverride( "lab_static" );

	m_WithFade    = AddHumanoid( "With a fade", kHumanoidX );
	m_WithoutFade = AddHumanoid( "Without it", -kHumanoidX );
}

void CrossfadeScene::Clear()
{
	EntityScene::Clear();
	m_Clip   = 0;
	m_BackIn = 0.0f;
	m_Time   = 0.0f;
	m_Samples.clear();
	m_WithFade    = nullptr;
	m_WithoutFade = nullptr;
}

AnimationComponent* CrossfadeScene::AddHumanoid( const char* name, float x )
{
	Entity& humanoid = Keep( *App::GetSession().GetCurrentLevel()->CreateEntity( name ) );
	humanoid.SetPosition( Vec3( x, 0.0f, 0.0f ) );
	humanoid.AddComponent<ModelComponent>()->SetModel( "humanoid" );
	AnimationComponent* animation = humanoid.AddComponent<AnimationComponent>().get();
	animation->SetAnimation( m_Clips[0] );

	// Note: Shows its first pose also while it is paused
	animation->SetAnimationTime( 0.0 );
	return animation;
}

void CrossfadeScene::Update()
{
	constexpr float kSecondsPerClip = 2.0f;

	if( HasPassed( kSecondsPerClip ) )
	{
		ChangeClips();
		m_BackIn = GetSetup() == kInterrupted ? m_FadeSeconds * 0.5f : 0.0f;
	}
	else if( m_BackIn > 0.0f )
	{
		m_BackIn -= GetFrameTime();
		if( m_BackIn <= 0.0f )
		{
			ChangeClips();
		}
	}
	RememberShares();

	constexpr float kTextHeight = 1.9f;
	DrawLabText( Vec3( kHumanoidX, kTextHeight, 0.0f ), "With a fade", Color::V_White );
	DrawLabText( Vec3( -kHumanoidX, kTextHeight, 0.0f ), "Without it", Color::V_White );
}

void CrossfadeScene::ChangeClips()
{
	m_Clip = 1 - m_Clip;
	m_WithFade->SetAnimation( m_Clips[m_Clip], m_FadeSeconds );
	m_WithoutFade->SetAnimation( m_Clips[m_Clip], 0.0f );
}

void CrossfadeScene::RememberShares()
{
	if( IsPaused() )
		return;

	m_Time += GetFrameTime();
	Sample sample;
	sample.time           = m_Time;
	const Crossfade& fade = m_WithFade->GetCrossfade();
	for( u32 i = 0; i < fade.GetClipCount(); ++i )
	{
		sample.shares[fade.GetClipName( i ) == m_Clips[0] ? 0 : 1] += fade.GetClipShare( i );
	}
	m_Samples.push_back( sample );
	std::erase_if( m_Samples, [this]( const Sample& each ) { return each.time < m_Time - kGraphSeconds; } );
}

void CrossfadeScene::DrawWindow()
{
	const Model* model = m_WithFade->GetOwner()->GetComponent<ModelComponent>()->GetModel();
	if( model == nullptr )
		return;

	bool bChanged = false;
	for( u32 i = 0; i < 2; ++i )
	{
		if( ImGui::BeginCombo( i == 0 ? "First clip" : "Second clip", m_Clips[i].c_str() ) )
		{
			for( const AnimationClip& clip : model->GetAnimationLib().clips )
			{
				// Note: Not the other one, as changing to the same clip shows nothing
				if( clip.name != m_Clips[1 - i] && ImGui::Selectable( clip.name.c_str(), clip.name == m_Clips[i] ) )
				{
					m_Clips[i] = clip.name;
					bChanged   = true;
				}
			}
			ImGui::EndCombo();
		}
	}
	ImGui::SliderFloat( "Fade", &m_FadeSeconds, 0.05f, 1.5f, "%.2f s", ImGuiSliderFlags_AlwaysClamp );
	if( ImGui::Button( "Start again (F5)" ) || bChanged )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void CrossfadeScene::DrawDetails()
{
	const u32 count = m_WithFade->GetCrossfade().GetClipCount();
	ImGui::Text( "%u %s playing", count, count == 1 ? "clip" : "clips" );
	for( u32 i = 0; i < 2; ++i )
	{
		const Color& color = GetClipColor( i );
		const float  share = m_Samples.empty() ? 0.0f : m_Samples.back().shares[i];
		ImGui::TextColored( ImVec4( color.r, color.g, color.b, 1.0f ), "%-6s %3.0f%%", m_Clips[i].c_str(), share * 100.0f );
	}
	DrawGraph();
}

void CrossfadeScene::DrawGraph() const
{
	constexpr float kHeight    = 80.0f;
	constexpr float kMargin    = 4.0f;
	constexpr float kThickness = 2.0f;

	// Note: The newest moment is at the right
	const ImVec2 corner = ImGui::GetCursorScreenPos();
	const ImVec2 size( ImGui::GetContentRegionAvail().x, kHeight );
	ImDrawList*  drawList = ImGui::GetWindowDrawList();
	drawList->AddRectFilled( corner, ImVec2( corner.x + size.x, corner.y + size.y ), ImGui::GetColorU32( ImGuiCol_FrameBg ) );
	for( u32 clip = 0; clip < 2; ++clip )
	{
		std::vector<ImVec2> points;
		for( const Sample& sample : m_Samples )
		{
			const float across = 1.0f - ( m_Time - sample.time ) / kGraphSeconds;
			points.push_back( ImVec2( corner.x + across * size.x, corner.y + kMargin + ( 1.0f - sample.shares[clip] ) * ( size.y - 2.0f * kMargin ) ) );
		}
		drawList->AddPolyline( points.data(), static_cast<int>( points.size() ), PackColor( GetClipColor( clip ) ), ImDrawFlags_None, kThickness );
	}
	ImGui::Dummy( size );
	ImGui::SetItemTooltip( "How much of the pose came from each clip in the last %.0f seconds", kGraphSeconds );
}
