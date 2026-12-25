#include "layersScene.h"

#include <app/components/animationComponent.h>
#include <app/editor/inspector.h>
#include <app/scene/entity.h>
#include <core/model/skeleton.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>

namespace
{
// Note: From white without the layer to green with only the layer
Color GetShareColor( float share )
{
	const Color& none = Color::V_White;
	const Color& all  = Color::V_Green;
	return Color( none.r + ( all.r - none.r ) * share, none.g + ( all.g - none.g ) * share, none.b + ( all.b - none.b ) * share, 1.0f );
}
} // namespace

LayersScene::LayersScene()
{
	LabSetup& waving     = AddSetup( "Waving", "It waves over any speed. Click a bone to wave from that one." );
	waving.view.target   = Vec3( 0.0f, 0.9f, 0.0f );
	waving.view.distance = 3.6f;
	waving.view.yaw      = 160.0f;
	waving.view.pitch    = -10.0f;
	waving.shadowSize    = 8.0f;
	SetHelp( "The layer plays on that bone and everything under it. From the chest it also stops the other arm, and from the pelvis the legs." );
}

void LayersScene::Build()
{
	Clear();
	AddFloor();
	m_Animation = AddHumanoid( "Humanoid", Vec3::V_Zero );
	m_Animation->SetBlendValue( m_Speed );
	m_Animation->SetBlendSpace( MakeSpeedSpace(), 0.0f );

	// Note: Shows the pose also while it is paused
	m_Animation->Update( 0.0f );
}

void LayersScene::Clear()
{
	EntityScene::Clear();
	m_NextWave  = 0.0f;
	m_Distance  = 0.0f;
	m_Animation = nullptr;
}

void LayersScene::Update()
{
	constexpr float kLineSpace = 0.5f;

	m_NextWave -= GetFrameTime();
	if( m_bWaves && m_NextWave <= 0.0f )
	{
		Wave();
	}

	// Note: The floor goes at the speed that the pose is made for, which takes a moment to follow the slider
	m_Distance = fmodf( m_Distance + m_Animation->GetCrossfade().GetBlendPlayer()->GetValue() * GetFrameTime(), kLineSpace );
	DrawFloorLines( kLineSpace, m_Distance );

	const Entity& humanoid = *m_Animation->GetOwner();
	if( ShowsDetails() && humanoid.GetSkeleton() != nullptr )
	{
		std::vector<Color> colors;
		for( u32 bone = 0; bone < humanoid.GetSkeleton()->GetBoneCount(); ++bone )
		{
			colors.push_back( GetShareColor( m_Animation->GetLayer().GetShare( bone ) ) );
		}
		DrawBones( humanoid, colors );
	}
}

void LayersScene::Wave()
{
	constexpr float kSecondsPerWave = 4.0f;

	// Note: While it waves, another bone goes on with the same wave
	if( !m_Animation->GetLayer().IsPlaying() )
	{
		m_NextWave = kSecondsPerWave;
	}
	m_Animation->PlayLayer( "wave", m_Bone, false, m_FadeSeconds );
}

void LayersScene::SetBone( const std::string& bone )
{
	if( bone == m_Bone )
		return;

	m_Bone = bone;
	if( m_bWaves )
	{
		Wave();
	}
}

void LayersScene::DrawWindow()
{
	const Skeleton* skeleton = m_Animation->GetOwner()->GetSkeleton();
	if( skeleton == nullptr || skeleton->IsEmpty() )
		return;

	constexpr float kTopSpeed = 5.0f;
	if( ImGui::SliderFloat( "Speed", &m_Speed, 0.0f, kTopSpeed, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_Animation->SetBlendValue( m_Speed );
	}
	if( ImGui::BeginCombo( "From", m_Bone.c_str(), ImGuiComboFlags_HeightLarge ) )
	{
		const SkeletonData& data = *skeleton->GetData();
		for( u32 i = 0; i < data.GetBoneCount(); ++i )
		{
			// Note: Without the bone of the mesh, which nothing is under
			const BoneData& bone   = data.bones[i];
			const bool      bAlone = bone.parent == BoneData::kNoParent && bone.end == i + 1;
			if( !bAlone && ImGui::Selectable( Inspector::GetBoneLabel( data, i ).c_str(), bone.name == m_Bone ) )
			{
				SetBone( bone.name );
			}
		}
		ImGui::EndCombo();
	}
	ImGui::SetItemTooltip( "The wave plays on this bone and everything under it. Clicking a bone of the humanoid does the same" );
	ImGui::SliderFloat( "Fade", &m_FadeSeconds, 0.0f, 1.0f, "%.2f s", ImGuiSliderFlags_AlwaysClamp );
	if( ImGui::Checkbox( "Waves", &m_bWaves ) )
	{
		m_NextWave = 0.0f;
		if( !m_bWaves )
		{
			m_Animation->StopLayer( m_FadeSeconds );
		}
	}
	ImGui::SameLine();
	if( ImGui::Button( "Start again (F5)" ) )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void LayersScene::DrawDetails()
{
	const Skeleton* skeleton = m_Animation->GetOwner()->GetSkeleton();
	const u32       bone     = skeleton != nullptr && !skeleton->IsEmpty() ? skeleton->GetData()->FindBone( m_Bone ) : BoneData::kNoParent;
	if( bone == BoneData::kNoParent )
		return;

	const float share = m_Animation->GetLayer().GetShare( bone );
	ImGui::ProgressBar( share, ImVec2( ImGui::GetContentRegionAvail().x * 0.7f, 0.0f ), "" );
	ImGui::SetItemTooltip( "How much of the bone comes from the layer. The bones have the same color in the scene" );
	ImGui::SameLine();
	ImGui::Text( "layer %3.0f%%", share * 100.0f );
	const u32 end = skeleton->GetData()->bones[bone].end;
	ImGui::Text( "%u of %zu bones", end - bone, skeleton->GetBoneCount() - 1 );
}

void LayersScene::OnClicked( const Ray& ray )
{
	const Entity& humanoid = *m_Animation->GetOwner();
	const u32     bone     = FindBone( humanoid, ray );
	if( bone != BoneData::kNoParent )
	{
		SetBone( humanoid.GetSkeleton()->GetData()->bones[bone].name );
	}
}
