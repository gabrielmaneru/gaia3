#include "animationPanel.h"

#include "curveOperations.h"
#include "editableModel.h"
#include "modelOperations.h"
#include "panelWidgets.h"

#include <app/editor/editorIcons.h>
#include <app/editor/editorShell.h>
#include <app/editor/editorStyle.h>
#include <app/editor/inspector.h>
#include <core/animation/clipSampling.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/system/log.h>
#include <core/system/time.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>

using namespace EditorStyle;
using namespace PanelWidgets;

struct AnimationPanel::TimeAxis
{
	i64    start         = 0;
	double ticksPerFrame = 1.0;
	int    endFrame      = 1;
	float  left          = 0.0f;
	float  right         = 0.0f;

	float  GetWidth() const { return right - left; }
	float  GetX( double frame ) const { return left + static_cast<float>( frame / endFrame ) * GetWidth(); }
	double GetFrameAt( float x ) const { return static_cast<double>( x - left ) / GetWidth() * endFrame; }
	int    GetNearestFrame( float x ) const { return Clamp( static_cast<int>( std::lround( GetFrameAt( x ) ) ), 0, endFrame ); }
	double GetFrame( i64 time ) const { return static_cast<double>( time - start ) / ticksPerFrame; }
	i64    GetTime( double frame ) const { return start + std::llround( frame * ticksPerFrame ); }
};

struct AnimationPanel::GraphAxes
{
	TimeAxis time;
	float    top             = 0.0f;
	float    bottom          = 0.0f;
	float    minValue        = 0.0f;
	float    maxValue        = 1.0f;
	float    pixelsPerSecond = 1.0f;

	float  GetPixelsPerValue() const { return ( bottom - top ) / ( maxValue - minValue ); }
	float  GetY( float value ) const { return bottom - ( value - minValue ) / ( maxValue - minValue ) * ( bottom - top ); }
	float  GetValueAt( float y ) const { return minValue + ( bottom - y ) / ( bottom - top ) * ( maxValue - minValue ); }
	ImVec2 GetPoint( const AnimationClip::Key& key ) const { return ImVec2( time.GetX( time.GetFrame( key.time ) ), GetY( key.value ) ); }

	// Note: side is 1 for the slope that leaves the key, and -1 for the one that arrives
	ImVec2 GetHandle( const ImVec2& key, double slope, float side ) const
	{
		constexpr float kHandleLength = 40.0f;
		const ImVec2    along( pixelsPerSecond, -static_cast<float>( slope ) * GetPixelsPerValue() );
		const float     length = sqrtf( along.x * along.x + along.y * along.y );
		return ImVec2( key.x + side * along.x / length * kHandleLength, key.y + side * along.y / length * kHandleLength );
	}
};

// Note: The slope handles of a key. A side only has one when the curve is cubic there
struct AnimationPanel::KeyHandles
{
	ImVec2                key;
	std::optional<ImVec2> arriving;
	std::optional<ImVec2> leaving;
};

namespace
{
constexpr const char* kRenamePopup    = "Rename Clip";
constexpr const char* kFindStepsPopup = "Find Steps";
constexpr const char* kNewFilePopup   = "New Clips File";

const char* GetClipLabel( const AnimationClip& clip )
{
	return clip.name.empty() ? "(unnamed clip)" : clip.name.c_str();
}

ImU32 GetAxisColor( int axis, bool bSelected )
{
	const ImVec4 kAxisColors[3] = { kColorAxisX, kColorAxisY, kColorAxisZ };
	return ImGui::GetColorU32( WithAlpha( kAxisColors[axis], bSelected ? 1.0f : 150.0f / 255.0f ) );
}

bool IsNear( const ImVec2& a, const ImVec2& b, float distance )
{
	return fabsf( a.x - b.x ) <= distance && fabsf( a.y - b.y ) <= distance;
}

// Note: Draws the label of a field, before it and on the same line
void DrawLabel( const char* text )
{
	ImGui::TextUnformatted( text );
	ImGui::SameLine();
}

// Note: The smallest number of frames between two lines that leaves room for a number
int GetFrameStep( float pixelsPerFrame )
{
	constexpr float kMinPixels = 40.0f;
	const int       kSteps[]   = { 1, 2, 5, 10, 20, 50, 100, 200, 500 };
	for( const int step : kSteps )
	{
		if( pixelsPerFrame * static_cast<float>( step ) >= kMinPixels )
			return step;
	}
	return 1000;
}

void DrawFrameLine( int frame, float x, float top, float bottom, float textY )
{
	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddLine( ImVec2( x, top ), ImVec2( x, bottom ), ImGui::GetColorU32( ImGuiCol_Border ) );
	drawList->AddText( ImVec2( x + 2.0f, textY ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), std::to_string( frame ).c_str() );
}

void DrawDiamond( float x, float y, const ImVec4& color )
{
	constexpr float kRadius = 5.0f;
	ImGui::GetWindowDrawList()->AddQuadFilled( ImVec2( x, y - kRadius ), ImVec2( x + kRadius, y ), ImVec2( x, y + kRadius ), ImVec2( x - kRadius, y ), ImGui::GetColorU32( color ) );
}

void DrawHandle( const ImVec2& key, const std::optional<ImVec2>& handle )
{
	if( !handle.has_value() )
		return;

	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddLine( key, *handle, ImGui::GetColorU32( kColorAccentBright ) );
	drawList->AddCircleFilled( *handle, 4.0f, ImGui::GetColorU32( kColorAccentBright ) );
}
} // namespace

AnimationClip::Curve* AnimationPanel::FindCurve( AnimationClip& clip, const CurveRef& ref )
{
	if( ref.layer < 0 || ref.layer >= static_cast<int>( clip.layers.size() ) )
		return nullptr;

	std::vector<AnimationClip::Channel>& channels = clip.layers[ref.layer].channels;
	if( ref.channel < 0 || ref.channel >= static_cast<int>( channels.size() ) || ref.axis < 0 || ref.axis > 2 )
		return nullptr;

	std::optional<AnimationClip::Curve>& curve = channels[ref.channel].curves[ref.axis];
	return curve.has_value() ? &*curve : nullptr;
}

const AnimationClip::Curve* AnimationPanel::FindCurve( const AnimationClip& clip, const CurveRef& ref )
{
	return FindCurve( const_cast<AnimationClip&>( clip ), ref );
}

const AnimationClip* AnimationPanel::GetShownClip() const
{
	const std::vector<AnimationClip>& clips = m_Model.GetSource().animationLib.clips;
	return m_ClipIndex >= 0 && m_ClipIndex < static_cast<int>( clips.size() ) ? &clips[m_ClipIndex] : nullptr;
}

bool AnimationPanel::CanAutoKey( const std::vector<u32>& bones ) const
{
	bool bCan = m_bAutoKey;
	for( const u32 bone : bones )
	{
		bCan = bCan && m_Model.GetSource().IsInSkeleton( bone );
	}
	return bCan;
}

double AnimationPanel::GetTicksPerFrame() const
{
	return static_cast<double>( AnimationClip::kTicksPerSecond ) / m_Model.GetSource().animationLib.frameRate;
}

int AnimationPanel::GetEndFrame( const AnimationClip& clip ) const
{
	return static_cast<int>( std::lround( static_cast<double>( clip.stop - clip.start ) / GetTicksPerFrame() ) );
}

i64 AnimationPanel::GetKeyTime( const AnimationClip& clip, int frame ) const
{
	return clip.start + std::llround( static_cast<double>( frame ) * GetTicksPerFrame() );
}

int AnimationPanel::GetCurrentFrame() const
{
	return static_cast<int>( std::lround( m_Time * m_Model.GetSource().animationLib.frameRate ) );
}

AnimationPanel::TimeAxis AnimationPanel::GetTimeAxis( const AnimationClip& clip, float left, float right ) const
{
	TimeAxis axis;
	axis.start         = clip.start;
	axis.ticksPerFrame = GetTicksPerFrame();
	axis.endFrame      = Max( 1, GetEndFrame( clip ) );
	axis.left          = left;
	axis.right         = right;
	return axis;
}

void AnimationPanel::GoToFrame( int frame )
{
	m_Time     = static_cast<double>( frame ) / m_Model.GetSource().animationLib.frameRate;
	m_bPlaying = false;
}

void AnimationPanel::PlayOn( double length )
{
	m_Time += static_cast<double>( Time::GetFrameTime() );
	if( m_Time <= length )
		return;

	if( m_bLoop && length > 0.0 )
	{
		m_Time = std::fmod( m_Time, length );
	}
	else
	{
		m_Time     = length;
		m_bPlaying = false;
	}
}

void AnimationPanel::Update( bool bAllowTestPose )
{
	// Note: An edit can remove the clip that is shown
	const AnimationClip* clip = GetShownClip();
	if( clip == nullptr )
	{
		m_ClipIndex = -1;
		m_bPlaying  = false;
	}

	if( bAllowTestPose && IsTestPosing() )
	{
		PoseTestSkeleton();
		return;
	}

	const SkeletonData& skeletonData = m_Model.GetSkeletonData();
	if( clip == nullptr || skeletonData.IsEmpty() )
	{
		m_Skeleton.Clear();
		return;
	}

	const double length = clip->GetLength();
	if( m_bPlaying )
	{
		PlayOn( length );
	}
	m_Time = Clamp( m_Time, 0.0, length );

	AnimPose pose( m_Model.GetDofData() );
	SampleClip( *clip, m_Time, pose );
	m_Skeleton.SetData( skeletonData );
	m_Skeleton.SetPose( pose.GetSkeletonPose() );
}

Matrix44 AnimationPanel::GetPosedObjectMatrix( u32 bone ) const
{
	if( bone < m_Skeleton.GetBoneCount() )
		return m_Skeleton.GetObjectMatrix( bone );

	// Note: At rest, a skinned model is drawn as it was bound, so its bones are shown where they were bound too
	const ModelSource& source = m_Model.GetSource();
	if( bone < source.GetBoneCount() && source.bones[bone].bBound )
		return source.skeleton.rootMatrix * source.bones[bone].bindMatrix;

	return source.GetBoneMatrix( bone );
}

Matrix44 AnimationPanel::GetPosedParentMatrix( u32 bone ) const
{
	const ModelSource& source = m_Model.GetSource();
	const u32          parent = bone < source.GetBoneCount() ? source.skeleton.bones[bone].parent : ModelSource::kNoIndex;
	return parent < source.GetBoneCount() ? GetPosedObjectMatrix( parent ) : source.skeleton.rootMatrix;
}

ScaledTransform AnimationPanel::GetPosedLocal( u32 bone ) const
{
	if( bone < m_Skeleton.GetBoneCount() )
		return m_Skeleton.GetPose().bones[bone];

	const Matrix44 parentMatrix = GetPosedParentMatrix( bone );
	if( parentMatrix.IsInvertible() )
		return GetScaledTransformFromMatrix44( Inverse( parentMatrix ) * GetPosedObjectMatrix( bone ) );

	// Note: The parent has a scale of 0 and no inverse, so this gives the bone's own transform
	const ModelSource& source = m_Model.GetSource();
	return bone < source.GetBoneCount() ? source.skeleton.bones[bone].defaultTransform : ScaledTransform();
}

void AnimationPanel::KeyBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices )
{
	const AnimationClip* clip = GetShownClip();
	if( clip == nullptr )
		return;

	// Note: Converts each matrix to the space of the bone's posed parent. The parent doesn't move, as no moved bone is under another one
	std::vector<u32>             keyed;
	std::vector<ScaledTransform> locals;
	for( u64 i = 0; i < bones.size(); ++i )
	{
		const Matrix44 parentMatrix = GetPosedParentMatrix( bones[i] );
		if( parentMatrix.IsInvertible() )
		{
			keyed.push_back( bones[i] );
			locals.push_back( GetScaledTransformFromMatrix44( Inverse( parentMatrix ) * modelMatrices[i] ) );
		}
	}

	GoToFrame( GetCurrentFrame() );
	const u64 clipIndex = static_cast<u64>( m_ClipIndex );
	const i64 time      = GetCurrentKeyTime( *clip );
	m_Model.UpdateLiveEdit( [clipIndex, time, &keyed, &locals]( ModelSource& source ) {
		for( u64 i = 0; i < keyed.size(); ++i )
		{
			ModelOperations::KeyBoneTransform( source, clipIndex, keyed[i], time, locals[i] );
		}
	} );
}

bool AnimationPanel::IsTestPosing() const
{
	return m_bTestPose && !IsClipShown() && !m_Model.GetSkeletonData().IsEmpty();
}

void AnimationPanel::PoseTestSkeleton()
{
	// Note: Starts from the rest pose as it is drawn, with bound bones where they were bound. It starts again whenever the bones change
	const SkeletonData& data  = m_Model.GetSkeletonData();
	const u32           count = static_cast<u32>( data.GetBoneCount() );
	if( m_TestPose.bones.size() != count )
	{
		ResetTestPose();
	}
	for( ScaledTransform& bone : m_TestPose.bones )
	{
		bone.rotation = Normalize( bone.rotation );
	}
	m_Skeleton.SetData( data );
	m_Skeleton.SetPose( m_TestPose );
}

void AnimationPanel::ResetTestPose()
{
	m_Skeleton.Clear();
	m_TestPose.bones.clear();
	for( u32 bone = 0; bone < m_Model.GetSkeletonData().GetBoneCount(); ++bone )
	{
		m_TestPose.bones.push_back( GetPosedLocal( bone ) );
	}
}

void AnimationPanel::SetTestPose( bool bOn )
{
	m_bTestPose = bOn;
	ResetTestPose();
}

void AnimationPanel::MoveTestBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices )
{
	for( u64 i = 0; i < bones.size(); ++i )
	{
		const Matrix44 parentMatrix = GetPosedParentMatrix( bones[i] );
		if( bones[i] < m_TestPose.bones.size() && parentMatrix.IsInvertible() )
		{
			m_TestPose.bones[bones[i]] = GetScaledTransformFromMatrix44( Inverse( parentMatrix ) * modelMatrices[i] );
		}
	}
	PoseTestSkeleton();
}

void AnimationPanel::BendBones( const std::vector<std::pair<u32, RigidTransform>>& bones )
{
	if( bones.empty() || m_Model.GetSkeletonData().IsEmpty() )
		return;

	// Note: Uses the test pose to pose the bones, and then puts back the one the user had
	const SkeletonPose testPose = m_TestPose;
	ResetTestPose();
	std::vector<Matrix44> bent;
	for( const auto& [bone, bend] : bones )
	{
		bent.push_back( MakeTranslation( bend.position ) * MakeRotation( bend.rotation ) * GetPosedObjectMatrix( bone ) );
	}

	// Note: Moves one bone at a time, as each one also moves the bones under it
	for( u64 i = 0; i < bones.size(); ++i )
	{
		MoveTestBones( { bones[i].first }, { bent[i] } );
	}
	m_TestPose = testPose;
}

void AnimationPanel::DrawSummary() const
{
	const ModelSource& source   = m_Model.GetSource();
	const bool         bSkinned = source.HasSkins();
	if( source.animationLib.IsEmpty() && !bSkinned )
		return;

	ImGui::SeparatorText( "Animation" );
	ShowWrappedNote( "Clips are played and keyed in the Timeline along the bottom" );

	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		if( !mesh.skin.IsEmpty() )
		{
			ImGui::Text( "Skin of %s, %llu bones", mesh.name.c_str(), static_cast<unsigned long long>( mesh.skin.bones.size() ) );
		}
	}
	for( const AnimationClip& clip : source.animationLib.clips )
	{
		u64 channels = 0;
		u64 keys     = 0;
		for( const AnimationClip::Layer& layer : clip.layers )
		{
			channels += layer.channels.size();
			for( const AnimationClip::Channel& channel : layer.channels )
			{
				for( const std::optional<AnimationClip::Curve>& curve : channel.curves )
				{
					keys += curve.has_value() ? curve->keys.size() : 0;
				}
			}
		}
		ImGui::Text( "%s  %.2f s", GetClipLabel( clip ), clip.GetLength() );
		ImGui::TextDisabled( "%llu layers, %llu animated values, %llu keys", static_cast<unsigned long long>( clip.layers.size() ), static_cast<unsigned long long>( channels ), static_cast<unsigned long long>( keys ) );
	}
}

void AnimationPanel::Draw( int selectedBone )
{
	if( ImGui::Begin( kWindow ) )
	{
		DrawContents( selectedBone >= 0 ? static_cast<u32>( selectedBone ) : ModelSource::kNoIndex );
	}
	ImGui::End();
}

void AnimationPanel::DrawContents( u32 bone )
{
	DrawFilePicker();
	ImGui::SameLine();
	DrawClipPicker();
	ImGui::SameLine();
	DrawClipButtons();
	ImGui::SameLine();
	const AnimationClip* clip = GetShownClip();
	if( clip == nullptr )
	{
		ImGui::TextDisabled( m_Model.GetSource().animationLib.IsEmpty() ? "The model has no clips yet" : "Pick a clip to play and key it" );
		return;
	}

	DrawPlayback( *clip );
	ImGui::SameLine();
	DrawKeyButtons( *clip, bone );

	// Note: Looks like the docked tabs: a dark strip, and a line in the accent color over the selected tab
	const ImVec2 stripStart = ImGui::GetCursorScreenPos();
	ImGui::GetWindowDrawList()->AddRectFilled( stripStart, ImVec2( stripStart.x + ImGui::GetContentRegionAvail().x, stripStart.y + ImGui::GetFrameHeight() ), ImGui::GetColorU32( kColorStrip ) );
	if( !ImGui::BeginTabBar( "##TimelineViews", ImGuiTabBarFlags_DrawSelectedOverline ) )
		return;

	if( ImGui::BeginTabItem( "Keys" ) )
	{
		DrawKeyTrack( *clip, bone );
		ImGui::EndTabItem();
	}
	if( ImGui::BeginTabItem( "Curves" ) )
	{
		DrawCurvesTab( *clip, bone );
		ImGui::EndTabItem();
	}
	if( ImGui::BeginTabItem( "Marks" ) )
	{
		DrawMarksTab( *clip );
		ImGui::EndTabItem();
	}
	ImGui::EndTabBar();
}

void AnimationPanel::DrawFilePicker()
{
	const EditableModelSource& source   = m_Model.GetSource();
	const std::string          name     = source.clipsName;
	bool                       bNewFile = false;
	ImGui::BeginDisabled( source.GetBoneCount() == 0 );
	ImGui::SetNextItemWidth( 210.0f );
	if( ImGui::BeginCombo( "##File", name.empty() ? "New file" : ( name + ".clips" ).c_str() ) )
	{
		if( ImGui::IsWindowAppearing() )
		{
			m_ClipsNames = m_Model.GetClipsNames();
		}
		for( const std::string& other : m_ClipsNames )
		{
			if( ImGui::Selectable( ( other + ".clips" ).c_str(), other == name ) && other != name && m_Model.UseClips( other ) )
			{
				ShowClip( -1 );
			}
		}
		if( !m_ClipsNames.empty() )
		{
			ImGui::Separator();
		}
		bNewFile = ImGui::Selectable( "New..." );
		ImGui::EndCombo();
	}
	ImGui::EndDisabled();
	ShowTooltip( "The .clips file with the clips, which every model with the same skeleton can use. The list has the ones for this skeleton. A new file gets its name when the model is saved" );

	if( bNewFile )
	{
		m_FileName[0] = '\0';
		m_bKeepClips  = name.empty();
		ImGui::OpenPopup( kNewFilePopup );
	}
	DrawNewFilePopup();

	ImGui::SameLine();
	if( EditorIcons::Button( "SaveClips", EditorIcon::Save, "Save only the clips, and the skeleton if its bones changed. Save and Export write them too", false, !m_Model.GetPath().empty() && source.GetBoneCount() > 0 ) )
	{
		m_Model.SaveClips();
	}
}

void AnimationPanel::DrawNewFilePopup()
{
	if( !ImGui::BeginPopupModal( kNewFilePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	ImGui::Checkbox( "Copy these clips", &m_bKeepClips );
	ShowTooltip( "The new file starts with the clips that are shown. Otherwise it starts empty" );
	if( EditorShell::DrawNamePrompt( "Create", m_FileName, sizeof( m_FileName ) ) )
	{
		if( m_Model.MakeNewClips( m_FileName, m_bKeepClips ) )
		{
			ShowClip( -1 );
		}
		else
		{
			GAIA_ERROR( "Model Editor: there is already a {}.clips", m_FileName );
		}
	}
	ImGui::EndPopup();
}

void AnimationPanel::DrawClipPicker()
{
	const AnimationClip* shown = GetShownClip();
	ImGui::SetNextItemWidth( 160.0f );
	if( ImGui::BeginCombo( "##Clip", shown != nullptr ? shown->name.c_str() : "Rest" ) )
	{
		if( ImGui::Selectable( "Rest", shown == nullptr ) )
		{
			ShowClip( -1 );
		}

		const std::vector<AnimationClip>& clips = m_Model.GetSource().animationLib.clips;
		for( int i = 0; i < static_cast<int>( clips.size() ); ++i )
		{
			ImGui::PushID( i );
			if( ImGui::Selectable( GetClipLabel( clips[i] ), i == m_ClipIndex ) && i != m_ClipIndex )
			{
				ShowClip( i );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Rest shows the model as it is edited, its skeleton where it was bound. A clip poses the model and its skeleton. Picking and the selection's outlines stay at rest" );
}

void AnimationPanel::ShowClip( int clipIndex )
{
	m_ClipIndex = clipIndex;
	m_Time      = 0.0;
	m_bPlaying  = m_bPlaying && clipIndex >= 0;
}

void AnimationPanel::DrawClipButtons()
{
	const u64  clipIndex = static_cast<u64>( m_ClipIndex );
	const bool bShown    = IsClipShown();
	if( EditorIcons::Button( "NewClip", EditorIcon::Add, "New clip, empty and one second long", false, m_Model.GetSource().GetBoneCount() > 0 ) )
	{
		u32 added = ModelSource::kNoIndex;
		if( m_Model.Apply( "New Clip", [&added]( ModelSource& source ) { return ( added = ModelOperations::AddClip( source ) ) != ModelSource::kNoIndex; } ) )
		{
			ShowClip( static_cast<int>( added ) );
		}
	}

	ImGui::SameLine();
	if( EditorIcons::Button( "DuplicateClip", EditorIcon::Duplicate, "Duplicate the clip, with its keys", false, bShown ) )
	{
		u32 added = ModelSource::kNoIndex;
		if( m_Model.Apply( "Duplicate Clip", [clipIndex, &added]( ModelSource& source ) { return ( added = ModelOperations::DuplicateClip( source, clipIndex ) ) != ModelSource::kNoIndex; } ) )
		{
			ShowClip( static_cast<int>( added ) );
		}
	}

	ImGui::SameLine();
	if( EditorIcons::Button( "RenameClip", EditorIcon::Rename, "Rename the clip. Levels find it by its name", false, bShown ) )
	{
		std::strncpy( m_RenameName, GetShownClip()->name.c_str(), sizeof( m_RenameName ) - 1 );
		m_RenameName[sizeof( m_RenameName ) - 1] = '\0';
		ImGui::OpenPopup( kRenamePopup );
	}
	DrawRenamePopup();

	// Note: Goes back to rest, so undoing it doesn't show another clip
	ImGui::SameLine();
	if( EditorIcons::Button( "DeleteClip", EditorIcon::Delete, "Delete the clip", false, bShown ) && m_Model.Apply( "Delete Clip", [clipIndex]( ModelSource& source ) { return ModelOperations::DeleteClip( source, clipIndex ); } ) )
	{
		ShowClip( -1 );
	}
}

void AnimationPanel::DrawRenamePopup()
{
	if( !ImGui::BeginPopupModal( kRenamePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	const AnimationClip* clip = GetShownClip();
	if( EditorShell::DrawNamePrompt( "Rename", m_RenameName, sizeof( m_RenameName ) ) && clip != nullptr && clip->name != m_RenameName )
	{
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		if( !m_Model.Apply( "Rename Clip", [this, clipIndex]( ModelSource& source ) { return ModelOperations::RenameClip( source, clipIndex, m_RenameName ); } ) )
		{
			GAIA_ERROR( "Model Editor: can't rename the clip to \"{}\", the name is empty or taken", m_RenameName );
		}
	}
	ImGui::EndPopup();
}

void AnimationPanel::DrawPlayback( const AnimationClip& clip )
{
	if( EditorIcons::Button( "Play", m_bPlaying ? EditorIcon::Pause : EditorIcon::Play, m_bPlaying ? "Pause the clip" : "Play the clip" ) )
	{
		m_bPlaying = !m_bPlaying;
	}
	ImGui::SameLine();
	DrawLabel( "Loop" );
	ImGui::Checkbox( "##Loop", &m_bLoop );

	// Note: Leaves room for five digits, and for the - and + buttons of the first field
	const ImGuiStyle& style       = ImGui::GetStyle();
	const float       digitsWidth = ImGui::CalcTextSize( "00000" ).x + style.FramePadding.x * 2.0f;
	const float       buttonWidth = ImGui::GetFrameHeight() + style.ItemInnerSpacing.x;
	ImGui::SameLine();
	DrawLabel( "Frame" );
	int frame = GetCurrentFrame();
	ImGui::SetNextItemWidth( digitsWidth + buttonWidth * 2.0f );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		GoToFrame( Clamp( frame, 0, GetEndFrame( clip ) ) );
	}

	ImGui::SameLine();
	DrawLabel( "End" );
	ImGui::SetNextItemWidth( digitsWidth );
	DrawEndField( clip );
}

void AnimationPanel::DrawEndField( const AnimationClip& clip )
{
	const int endFrame = GetEndFrame( clip );
	if( !m_bEditingEndFrame )
	{
		m_EndFrameEdit = endFrame;
	}
	ImGui::InputInt( "##End", &m_EndFrameEdit, 0 );
	m_bEditingEndFrame = ImGui::IsItemActive();
	ShowTooltip( "The clip's last frame, set once you press Enter or click away. Keys after it stay but don't play" );
	if( ImGui::IsItemDeactivatedAfterEdit() && m_EndFrameEdit != endFrame && m_EndFrameEdit > 0 )
	{
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		const i64 stop      = GetKeyTime( clip, m_EndFrameEdit );
		m_Model.Apply( "Set Clip End", [clipIndex, stop]( ModelSource& source ) {
			source.animationLib.clips[clipIndex].stop = stop;
			return true;
		} );
	}
}

void AnimationPanel::DrawKeyButtons( const AnimationClip& clip, u32 bone )
{
	const bool             bEveryBone = bone == ModelSource::kNoIndex;
	const u64              clipIndex  = static_cast<u64>( m_ClipIndex );
	const i64              now        = GetCurrentKeyTime( clip );
	const std::vector<i64> times      = ModelOperations::GetKeyTimes( clip, bone );
	const bool             bKeyNow    = Contains( times, now );

	DrawLabel( "Auto Key" );
	ImGui::Checkbox( "##AutoKey", &m_bAutoKey );
	ShowTooltip( "Moving, turning or scaling a bone or group while a clip is shown keys it at the current frame, only what changed" );

	ImGui::SameLine();
	const bool bInSkeleton = m_Model.GetSource().IsInSkeleton( bone );
	ImGui::BeginDisabled( !bInSkeleton );
	if( ImGui::Button( "Key" ) )
	{
		const ScaledTransform local = GetPosedLocal( bone );
		m_Model.Apply( "Set Key", [clipIndex, bone, now, &local]( ModelSource& source ) { return ModelOperations::KeyBoneTransform( source, clipIndex, bone, now, local, true ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Keys the selected bone's position, rotation and scale at the current frame, as it is now" );

	ImGui::SameLine();
	ImGui::BeginDisabled( !bKeyNow );
	if( ImGui::Button( "Delete Key" ) )
	{
		m_Model.Apply( "Delete Keys", [clipIndex, bone, now]( ModelSource& source ) { return ModelOperations::DeleteKeys( source, clipIndex, bone, now ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( bEveryBone ? "Removes every bone's keys at the current frame" : "Removes the selected bone's keys at the current frame" );

	ImGui::SameLine();
	if( ImGui::Button( "Match Ends" ) )
	{
		m_Model.Apply( "Match Ends", [clipIndex]( ModelSource& source ) { return ModelOperations::MatchClipEnds( source, clipIndex ); } );
	}
	ShowTooltip( "Ends the clip as it starts, at the same speed, so it loops without a stop. It changes every bone's keys at the last frame" );

	ImGui::SameLine();
	if( bEveryBone )
	{
		ImGui::TextDisabled( "Keys of every bone" );
	}
	else
	{
		const ModelSource& source = m_Model.GetSource();
		const char*        name   = bone < source.GetBoneCount() ? source.skeleton.bones[bone].name.c_str() : "";
		ImGui::TextDisabled( bInSkeleton ? "Keys of %s" : "%s isn't in the skeleton, so clips don't move it", name );
	}
}

void AnimationPanel::DrawKeyTrack( const AnimationClip& clip, u32 bone )
{
	// Note: Leaves room at both ends for the keys there
	constexpr float        kPadding = 10.0f;
	const std::vector<i64> times    = ModelOperations::GetKeyTimes( clip, bone );
	const ImVec2           origin   = ImGui::GetCursorScreenPos();
	const ImVec2           size( Max( ImGui::GetContentRegionAvail().x, 100.0f ), Max( ImGui::GetContentRegionAvail().y, 36.0f ) );
	const ImVec2           end( origin.x + size.x, origin.y + size.y );
	const TimeAxis         axis        = GetTimeAxis( clip, origin.x + kPadding, end.x - kPadding );
	const float            rulerBottom = origin.y + ImGui::GetFontSize() + 2.0f;
	const float            keysY       = origin.y + size.y * 0.6f;

	ImGui::InvisibleButton( "##Track", size );
	DragOnTrack( clip, bone, axis, rulerBottom, keysY );
	const bool bDragging = m_bDraggingKey && ImGui::IsItemActive();

	ImGui::GetWindowDrawList()->AddRectFilled( origin, end, ImGui::GetColorU32( ImGuiCol_FrameBg ) );
	const int step = GetFrameStep( axis.GetWidth() / static_cast<float>( axis.endFrame ) );
	for( int frame = 0; frame <= axis.endFrame; frame += step )
	{
		DrawFrameLine( frame, axis.GetX( frame ), origin.y, end.y, origin.y );
	}

	DrawMarks( clip, axis, rulerBottom, end.y );
	const i64 now = GetCurrentKeyTime( clip );
	for( const i64 time : times )
	{
		ImVec4 color = time == now ? kColorAccentBright : kColorTextBright;
		if( bDragging && time == m_DraggedKeyTime )
		{
			color = ImGui::GetStyleColorVec4( ImGuiCol_TextDisabled );
		}
		DrawDiamond( axis.GetX( axis.GetFrame( time ) ), keysY, color );
	}
	if( bDragging )
	{
		DrawDiamond( axis.GetX( m_DragFrame ), keysY, kColorAccentBright );
	}

	DrawTimeHandle( origin.y, end.y, axis.GetX( m_Time * m_Model.GetSource().animationLib.frameRate ) );
}

void AnimationPanel::DragOnTrack( const AnimationClip& clip, u32 bone, const TimeAxis& axis, float rulerBottom, float keysY )
{
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	if( ImGui::IsItemActivated() )
	{
		// Note: A click on the ruler, or on the time's line away from the keys, always moves the time. So the line can be dragged off a key
		const bool bOnKeyRow = mouse.y > rulerBottom && fabsf( mouse.y - keysY ) <= 7.0f;
		m_bDraggingKey       = false;
		for( const i64 time : ModelOperations::GetKeyTimes( clip, bone ) )
		{
			if( bOnKeyRow && fabsf( axis.GetX( axis.GetFrame( time ) ) - mouse.x ) <= 6.0f )
			{
				m_bDraggingKey   = true;
				m_DraggedKeyTime = time;
			}
		}
	}

	if( ImGui::IsItemActive() )
	{
		m_bPlaying  = false;
		m_DragFrame = axis.GetNearestFrame( mouse.x );
		if( !m_bDraggingKey )
		{
			GoToFrame( m_DragFrame );
		}
	}

	if( ImGui::IsItemDeactivated() && m_bDraggingKey )
	{
		m_bDraggingKey      = false;
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		const i64 from      = m_DraggedKeyTime;
		const i64 to        = GetKeyTime( clip, m_DragFrame );
		m_Model.Apply( "Move Keys", [clipIndex, bone, from, to]( ModelSource& source ) { return ModelOperations::MoveKeys( source, clipIndex, bone, from, to ); } );
		GoToFrame( m_DragFrame );
	}
}

void AnimationPanel::DrawTimeHandle( float top, float bottom, float x ) const
{
	ImDrawList*       drawList = ImGui::GetWindowDrawList();
	const std::string frame    = std::to_string( GetCurrentFrame() );
	const ImVec2      textSize = ImGui::CalcTextSize( frame.c_str() );
	const ImVec2      boxMin( x - textSize.x * 0.5f - 4.0f, top );
	const ImVec2      boxMax( x + textSize.x * 0.5f + 4.0f, top + textSize.y + 2.0f );
	drawList->AddLine( ImVec2( x, top ), ImVec2( x, bottom ), ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddRectFilled( boxMin, boxMax, ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddText( ImVec2( boxMin.x + 4.0f, top + 1.0f ), ImGui::GetColorU32( ImGuiCol_Text ), frame.c_str() );
}

void AnimationPanel::DrawMarks( const AnimationClip& clip, const TimeAxis& axis, float top, float bottom ) const
{
	ImDrawList* drawList = ImGui::GetWindowDrawList();
	for( int i = 0; i < static_cast<int>( clip.marks.size() ); ++i )
	{
		const double frame = i == m_DraggedMark ? static_cast<double>( m_DragFrame ) : axis.GetFrame( clip.marks[i].time );
		const float  x     = axis.GetX( frame );
		const ImU32  color = ImGui::GetColorU32( i == m_DraggedMark ? kColorAccentBright : kColorTextBright );
		drawList->AddLine( ImVec2( x, top ), ImVec2( x, bottom ), color );
		drawList->AddTriangleFilled( ImVec2( x, top ), ImVec2( x + 7.0f, top + 4.0f ), ImVec2( x, top + 8.0f ), color );
		drawList->AddText( ImVec2( x + 9.0f, top - 2.0f ), color, clip.marks[i].name.c_str() );
	}
}

void AnimationPanel::DrawMarksTab( const AnimationClip& clip )
{
	const float listWidth = ImGui::GetFontSize() * 22.0f;
	if( ImGui::BeginChild( "##MarkList", ImVec2( listWidth, 0.0f ), ImGuiChildFlags_Borders ) )
	{
		DrawGroundSpeed( clip );
		DrawMarkList( clip );
	}
	ImGui::EndChild();
	ImGui::SameLine();
	if( ImGui::BeginChild( "##MarkTrack", ImVec2( 0.0f, 0.0f ), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse ) )
	{
		DrawMarkTrack( clip );
	}
	ImGui::EndChild();
}

void AnimationPanel::DrawGroundSpeed( const AnimationClip& clip )
{
	if( !m_bEditingSpeed )
	{
		m_SpeedEdit = clip.groundSpeed;
	}
	DrawLabel( "Ground speed" );
	ImGui::SetNextItemWidth( ImGui::GetFontSize() * 5.0f );
	ImGui::InputFloat( "##GroundSpeed", &m_SpeedEdit, 0.0f, 0.0f, "%.2f" );
	m_bEditingSpeed = ImGui::IsItemActive();
	ShowTooltip( "In m/s, how fast the entity has to go for the feet to stay in place. 0 for a clip that isn't for moving" );
	if( ImGui::IsItemDeactivatedAfterEdit() && m_SpeedEdit != clip.groundSpeed && m_SpeedEdit >= 0.0f )
	{
		const u64   clipIndex = static_cast<u64>( m_ClipIndex );
		const float speed     = m_SpeedEdit;
		m_Model.Apply( "Set Ground Speed", [clipIndex, speed]( ModelSource& source ) {
			source.animationLib.clips[clipIndex].groundSpeed = speed;
			return true;
		} );
	}
}

void AnimationPanel::DrawMarkList( const AnimationClip& clip )
{
	const u64 clipIndex = static_cast<u64>( m_ClipIndex );
	if( ImGui::Button( "Add Mark" ) )
	{
		const i64 now = GetCurrentKeyTime( clip );
		m_Model.Apply( "Add Mark", [clipIndex, now]( ModelSource& source ) { return ModelOperations::AddMark( source, clipIndex, "mark", now ); } );
	}
	ShowTooltip( "Marks the current frame with a name, which a state machine can wait for" );
	ImGui::SameLine();
	if( ImGui::Button( "Find Steps" ) )
	{
		ImGui::OpenPopup( kFindStepsPopup );
	}
	ShowTooltip( "Marks when the feet pass each other, and finds the ground speed" );
	DrawFindStepsPopup();

	for( int i = 0; i < static_cast<int>( clip.marks.size() ); ++i )
	{
		ImGui::PushID( i );
		DrawMarkName( clip, i );
		ImGui::SameLine();
		const double ticks = static_cast<double>( clip.marks[i].time - clip.start );
		ImGui::TextDisabled( "%.1f", ticks / GetTicksPerFrame() );
		ShowTooltip( "Its frame. Drag it on the right to move it" );
		ImGui::SameLine();
		const bool bDelete = EditorIcons::Button( "DeleteMark", EditorIcon::Delete, "Delete the mark" );
		ImGui::PopID();
		if( bDelete )
		{
			m_Model.Apply( "Delete Mark", [clipIndex, i]( ModelSource& source ) { return ModelOperations::DeleteMark( source, clipIndex, static_cast<u64>( i ) ); } );
			break;
		}
	}
}

void AnimationPanel::DrawMarkName( const AnimationClip& clip, int mark )
{
	// Note: The typed name is kept while its field is being edited
	const bool bEdited                     = mark == m_EditedMark;
	char       shown[sizeof( m_MarkName )] = {};
	std::strncpy( shown, clip.marks[mark].name.c_str(), sizeof( shown ) - 1 );
	ImGui::SetNextItemWidth( ImGui::GetFontSize() * 12.0f );
	ImGui::InputText( "##MarkName", bEdited ? m_MarkName : shown, sizeof( m_MarkName ) );
	if( ImGui::IsItemActivated() )
	{
		m_EditedMark = mark;
		std::memcpy( m_MarkName, shown, sizeof( m_MarkName ) );
	}
	if( bEdited && !ImGui::IsItemActive() )
	{
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		m_EditedMark        = -1;
		m_Model.Apply( "Rename Mark", [this, clipIndex, mark]( ModelSource& source ) { return ModelOperations::RenameMark( source, clipIndex, static_cast<u64>( mark ), m_MarkName ); } );
	}
}

void AnimationPanel::DrawFindStepsPopup()
{
	if( !ImGui::BeginPopup( kFindStepsPopup ) )
		return;

	const SkeletonData& skeleton = m_Model.GetSkeletonData();
	if( ImGui::IsWindowAppearing() )
	{
		// Note: The first two that look like feet, when none were chosen yet
		int found = 0;
		for( const BoneData& bone : skeleton.bones )
		{
			const bool bFoot = bone.name.find( "Foot" ) != std::string::npos || bone.name.find( "foot" ) != std::string::npos;
			if( bFoot && found < 2 && m_Feet[found].empty() )
			{
				m_Feet[found] = bone.name;
				++found;
			}
		}
	}
	DrawFootPicker( "First foot", m_Feet[0] );
	DrawFootPicker( "Second foot", m_Feet[1] );

	const u32 feet[2] = { skeleton.FindBone( m_Feet[0] ), skeleton.FindBone( m_Feet[1] ) };
	ImGui::BeginDisabled( feet[0] == BoneData::kNoParent || feet[1] == BoneData::kNoParent || feet[0] == feet[1] );
	if( ImGui::Button( "Find" ) )
	{
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		if( !m_Model.Apply( "Find Steps", [clipIndex, &feet]( ModelSource& source ) { return ModelOperations::FindSteps( source, clipIndex, feet[0], feet[1] ); } ) )
		{
			GAIA_ERROR( "Model Editor: {} and {} don't walk in this clip", m_Feet[0], m_Feet[1] );
		}
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndDisabled();
	ShowTooltip( "Replaces the marks called feetTogether and the ground speed. The other marks stay" );
	ImGui::EndPopup();
}

void AnimationPanel::DrawFootPicker( const char* label, std::string& foot ) const
{
	const SkeletonData& skeleton = m_Model.GetSkeletonData();
	if( !ImGui::BeginCombo( label, foot.c_str(), ImGuiComboFlags_HeightLarge ) )
		return;

	for( u32 i = 0; i < skeleton.GetBoneCount(); ++i )
	{
		ImGui::PushID( static_cast<int>( i ) );
		if( ImGui::Selectable( Inspector::GetBoneLabel( skeleton, i ).c_str(), skeleton.bones[i].name == foot ) )
		{
			foot = skeleton.bones[i].name;
		}
		ImGui::PopID();
	}
	ImGui::EndCombo();
}

void AnimationPanel::DrawMarkTrack( const AnimationClip& clip )
{
	// Note: The names of the last ones need room at the right
	constexpr float kPadding = 10.0f;
	const float     nameRoom = ImGui::GetFontSize() * 7.0f;
	const ImVec2    origin   = ImGui::GetCursorScreenPos();
	const ImVec2    size( Max( ImGui::GetContentRegionAvail().x, 100.0f + nameRoom ), Max( ImGui::GetContentRegionAvail().y, 36.0f ) );
	const ImVec2    end( origin.x + size.x, origin.y + size.y );
	const TimeAxis  axis        = GetTimeAxis( clip, origin.x + kPadding, end.x - nameRoom );
	const float     rulerBottom = origin.y + ImGui::GetFontSize() + 2.0f;

	ImGui::GetWindowDrawList()->AddRectFilled( origin, end, ImGui::GetColorU32( ImGuiCol_FrameBg ) );
	const int step = GetFrameStep( axis.GetWidth() / static_cast<float>( axis.endFrame ) );
	for( int frame = 0; frame <= axis.endFrame; frame += step )
	{
		DrawFrameLine( frame, axis.GetX( frame ), origin.y, end.y, origin.y );
	}
	DrawMarks( clip, axis, rulerBottom + 4.0f, end.y );
	DrawTimeHandle( origin.y, end.y, axis.GetX( m_Time * m_Model.GetSource().animationLib.frameRate ) );

	ImGui::InvisibleButton( "##Track", size );
	DragMark( clip, axis );
}

void AnimationPanel::DragMark( const AnimationClip& clip, const TimeAxis& axis )
{
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	if( ImGui::IsItemActivated() )
	{
		// Note: A click on the ruler, or away from the marks, moves the time
		constexpr float kNear       = 6.0f;
		const float     rulerBottom = ImGui::GetItemRectMin().y + ImGui::GetFontSize() + 2.0f;
		m_DraggedMark               = -1;
		for( int i = 0; i < static_cast<int>( clip.marks.size() ); ++i )
		{
			if( mouse.y > rulerBottom && fabsf( axis.GetX( axis.GetFrame( clip.marks[i].time ) ) - mouse.x ) <= kNear )
			{
				m_DraggedMark = i;
			}
		}
	}

	if( ImGui::IsItemActive() )
	{
		m_bPlaying  = false;
		m_DragFrame = axis.GetNearestFrame( mouse.x );
		GoToFrame( m_DragFrame );
	}

	if( ImGui::IsItemDeactivated() && m_DraggedMark >= 0 )
	{
		const u64 clipIndex = static_cast<u64>( m_ClipIndex );
		const u64 mark      = static_cast<u64>( m_DraggedMark );
		const i64 time      = GetKeyTime( clip, m_DragFrame );
		const int before    = static_cast<int>( std::lround( axis.GetFrame( clip.marks[mark].time ) ) );
		m_DraggedMark       = -1;

		// Note: A click without moving leaves a mark between two frames where it was
		if( m_DragFrame != before )
		{
			m_Model.Apply( "Move Mark", [clipIndex, mark, time]( ModelSource& source ) { return ModelOperations::MoveMark( source, clipIndex, mark, time ); } );
		}
	}
}

void AnimationPanel::DrawCurvesTab( const AnimationClip& clip, u32 bone )
{
	if( bone >= m_Model.GetSource().GetBoneCount() )
	{
		ImGui::TextDisabled( "Select a bone or group to see its curves" );
		return;
	}

	DropMissingSelection( clip, bone );

	const float listWidth = ImGui::GetFontSize() * 16.0f;
	if( ImGui::BeginChild( "##CurveList", ImVec2( listWidth, 0.0f ), ImGuiChildFlags_Borders ) )
	{
		DrawCurveList( clip, bone );
		DrawSelectedKeyTools( clip );
	}
	ImGui::EndChild();
	ImGui::SameLine();
	if( ImGui::BeginChild( "##CurveGraph", ImVec2( 0.0f, 0.0f ), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse ) )
	{
		DrawCurveGraph( clip, bone );
	}
	ImGui::EndChild();
}

void AnimationPanel::DropMissingSelection( const AnimationClip& clip, u32 bone )
{
	const AnimationClip::Curve* selected = FindCurve( clip, m_SelectedCurve );
	if( selected == nullptr || clip.layers[m_SelectedCurve.layer].channels[m_SelectedCurve.channel].bone != bone )
	{
		m_SelectedCurve = CurveRef();
		m_SelectedKey   = -1;
	}
	else if( m_SelectedKey >= static_cast<int>( selected->keys.size() ) )
	{
		m_SelectedKey = -1;
	}
}

void AnimationPanel::DrawCurveList( const AnimationClip& clip, u32 bone )
{
	// Note: In the order of AnimationClip::Target
	const char* const kPropertyLabels[3] = { "Position", "Rotation", "Scale" };

	bool bAny = false;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		const std::vector<AnimationClip::Channel>& channels = clip.layers[layer].channels;
		for( int channel = 0; channel < static_cast<int>( channels.size() ); ++channel )
		{
			if( channels[channel].bone != bone )
				continue;

			bAny               = true;
			const int property = static_cast<int>( channels[channel].target );
			ImGui::TextDisabled( "%s", kPropertyLabels[property] );
			for( int axis = 0; axis < 3; ++axis )
			{
				const CurveRef ref{ layer, channel, axis };
				if( const AnimationClip::Curve* curve = FindCurve( clip, ref ) )
				{
					ImGui::PushID( layer * 100000 + channel * 3 + axis );
					DrawCurveRow( { ref, curve }, property );
					ImGui::PopID();
				}
			}
		}
	}
	if( !bAny )
	{
		ImGui::TextDisabled( "Nothing of it is animated. Move it with Auto Key on, or press Key in the Timeline" );
	}
}

void AnimationPanel::DrawCurveRow( const ShownCurve& shown, int property )
{
	const char* const kAxisLabels[3] = { "X", "Y", "Z" };

	const int axis = shown.ref.axis;
	ImGui::Checkbox( "##Show", &m_bShowCurves[property][axis] );
	ShowTooltip( "Shows the curve in the graph" );
	ImGui::SameLine();
	ImGui::PushStyleColor( ImGuiCol_Text, GetAxisColor( axis, true ) );
	const std::string label = std::string( kAxisLabels[axis] ) + "  " + std::to_string( shown.curve->keys.size() ) + " keys";
	if( ImGui::Selectable( label.c_str(), shown.ref == m_SelectedCurve ) )
	{
		m_SelectedCurve               = shown.ref;
		m_SelectedKey                 = -1;
		m_bShowCurves[property][axis] = true;
	}
	ImGui::PopStyleColor();
}

void AnimationPanel::EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationClip::Curve& )>& edit )
{
	const CurveRef ref       = m_SelectedCurve;
	const u64      clipIndex = static_cast<u64>( m_ClipIndex );
	auto           applyFn   = [ref, clipIndex, &edit]( ModelSource& source ) {
		AnimationClip::Curve* curve = clipIndex < source.animationLib.clips.size() ? FindCurve( source.animationLib.clips[clipIndex], ref ) : nullptr;
		return curve != nullptr && edit( *curve );
	};

	if( !bLive )
	{
		m_Model.Apply( label, applyFn );
		return;
	}
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveEdit( [&applyFn]( ModelSource& source ) { applyFn( source ); } );
}

void AnimationPanel::DrawSelectedKeyTools( const AnimationClip& clip )
{
	const AnimationClip::Curve* curve = FindCurve( clip, m_SelectedCurve );
	if( curve == nullptr )
		return;

	ImGui::SeparatorText( "Key" );
	DrawInsertAndDelete( clip );
	if( m_SelectedKey < 0 )
	{
		ImGui::TextDisabled( "Click a key in the graph" );
		return;
	}

	// Note: While a field is dragged the changes are one undo step, which ends when it is released
	DrawKeyPlace( clip, curve->keys[m_SelectedKey] );
	DrawInterpolation( *curve );
	DrawSlopes( *curve );
}

void AnimationPanel::DrawInsertAndDelete( const AnimationClip& clip )
{
	if( ImGui::Button( "Insert Key" ) )
	{
		const i64 time  = GetCurrentKeyTime( clip );
		u64       added = 0;
		EditSelectedCurve( "Insert Key", false, [time, &added]( AnimationClip::Curve& edited ) {
			const u64 count = edited.keys.size();
			added           = CurveOperations::InsertKey( edited, time );
			return edited.keys.size() != count;
		} );
		m_SelectedKey = static_cast<int>( added );
	}
	ShowTooltip( "Adds a key to the selected curve at the current frame, where the curve already is, so its shape stays" );

	ImGui::SameLine();
	ImGui::BeginDisabled( m_SelectedKey < 0 );
	if( ImGui::Button( "Delete" ) )
	{
		const int index = m_SelectedKey;
		EditSelectedCurve( "Delete Key", false, [index]( AnimationClip::Curve& edited ) {
			edited.keys.erase( edited.keys.begin() + index );
			return true;
		} );
		m_SelectedKey = -1;
	}
	ImGui::EndDisabled();
	ShowTooltip( "Removes the selected key" );
}

void AnimationPanel::DrawKeyPlace( const AnimationClip& clip, const AnimationClip::Key& key )
{
	const u64 index = static_cast<u64>( m_SelectedKey );
	int       frame = static_cast<int>( std::lround( static_cast<double>( key.time - clip.start ) / GetTicksPerFrame() ) );
	float     value = key.value;
	Inspector::PropertyLabel( "Frame" );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		const i64 time = GetKeyTime( clip, frame );
		EditSelectedCurve( "Move Key", true, [index, time]( AnimationClip::Curve& edited ) { return CurveOperations::MoveKey( edited, index, time, edited.keys[index].value ); } );
	}
	ShowTooltip( "Moves the key to another frame, between the keys either side" );
	Inspector::PropertyLabel( "Value" );
	if( ImGui::DragFloat( "##Value", &value, 0.01f ) )
	{
		EditSelectedCurve( "Set Key Value", true, [index, value]( AnimationClip::Curve& edited ) { return CurveOperations::MoveKey( edited, index, edited.keys[index].time, value ); } );
	}
}

void AnimationPanel::DrawInterpolation( const AnimationClip::Curve& curve )
{
	constexpr int     kCount          = 3;
	const char* const kLabels[kCount] = { "Constant", "Linear", "Cubic" };
	const i32         kFlags[kCount]  = { AnimationClip::Key::kConstant, AnimationClip::Key::kLinear, AnimationClip::Key::kCubic };

	// Note: Any other interpolation is shown as Cubic
	const u64 index   = static_cast<u64>( m_SelectedKey );
	int       current = kCount - 1;
	for( int i = 0; i < kCount; ++i )
	{
		if( CurveOperations::GetInterpolation( curve, index ) == kFlags[i] )
		{
			current = i;
		}
	}

	Inspector::PropertyLabel( "Leaves" );
	if( ImGui::BeginCombo( "##Leaves", kLabels[current] ) )
	{
		for( int i = 0; i < kCount; ++i )
		{
			if( ImGui::Selectable( kLabels[i], i == current ) && i != current )
			{
				const i32 flags = kFlags[i];
				EditSelectedCurve( "Set Interpolation", false, [index, flags]( AnimationClip::Curve& edited ) {
					CurveOperations::SetInterpolation( edited, index, flags );
					return true;
				} );
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "How the curve goes on to the next key: holding the value, in a straight line, or a smooth curve following the slopes" );
}

void AnimationPanel::DrawSlopes( const AnimationClip::Curve& curve )
{
	// Note: Both slopes change together unless they are broken
	const u64  index      = static_cast<u64>( m_SelectedKey );
	const i32  flags      = curve.keys[index].flags;
	const bool bOwnSlopes = ( flags & AnimationClip::Key::kTangentUser ) != 0;
	const bool bBroken    = ( flags & AnimationClip::Key::kTangentBreak ) != 0;
	float      arriving   = static_cast<float>( curve.GetArrivingSlope( index ) );
	float      leaving    = static_cast<float>( curve.GetLeavingSlope( index ) );
	ImGui::TextDisabled( bOwnSlopes ? "Its own slopes" : "Slopes worked out from the keys around" );

	Inspector::PropertyLabel( "In" );
	const bool bArrivingChanged = ImGui::DragFloat( "##In", &arriving, 0.05f );
	ShowTooltip( "The slope the curve arrives with, in value per second" );
	if( bArrivingChanged && !bBroken )
	{
		leaving = arriving;
	}

	Inspector::PropertyLabel( "Out" );
	const bool bLeavingChanged = ImGui::DragFloat( "##Out", &leaving, 0.05f );
	ShowTooltip( "The slope the curve leaves with, in value per second" );
	if( bLeavingChanged && !bBroken )
	{
		arriving = leaving;
	}

	if( bArrivingChanged || bLeavingChanged )
	{
		EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationClip::Curve& edited ) {
			CurveOperations::SetSlopes( edited, index, arriving, leaving );
			return true;
		} );
	}

	bool bBreak = bBroken;
	Inspector::PropertyLabel( "Broken" );
	if( ImGui::Checkbox( "##Broken", &bBreak ) )
	{
		EditSelectedCurve( bBreak ? "Break Slopes" : "Join Slopes", false, [index]( AnimationClip::Curve& edited ) {
			edited.keys[index].flags ^= AnimationClip::Key::kTangentBreak;
			return true;
		} );
	}
	ShowTooltip( "Lets the slopes in and out differ, so the curve can turn a vertex at the key" );

	ImGui::SameLine();
	ImGui::BeginDisabled( !bOwnSlopes );
	if( ImGui::Button( "Auto" ) )
	{
		EditSelectedCurve( "Auto Slopes", false, [index]( AnimationClip::Curve& edited ) {
			CurveOperations::SetAutoSlopes( edited, index );
			return true;
		} );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Goes back to slopes worked out from the keys around" );
}

std::vector<AnimationPanel::ShownCurve> AnimationPanel::GetShownCurves( const AnimationClip& clip, u32 bone ) const
{
	std::vector<ShownCurve> shown;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		const std::vector<AnimationClip::Channel>& channels = clip.layers[layer].channels;
		for( int channel = 0; channel < static_cast<int>( channels.size() ); ++channel )
		{
			if( channels[channel].bone != bone )
				continue;

			const int property = static_cast<int>( channels[channel].target );
			for( int axis = 0; axis < 3; ++axis )
			{
				const CurveRef              ref{ layer, channel, axis };
				const AnimationClip::Curve* curve = FindCurve( clip, ref );
				if( curve != nullptr && m_bShowCurves[property][axis] && !( ref == m_SelectedCurve ) )
				{
					shown.push_back( { ref, curve } );
				}
			}
		}
	}

	// Note: Drawn last, so it is over the other curves
	if( const AnimationClip::Curve* selected = FindCurve( clip, m_SelectedCurve ) )
	{
		shown.push_back( { m_SelectedCurve, selected } );
	}
	return shown;
}

void AnimationPanel::FitCurveRange( const std::vector<ShownCurve>& shown, const TimeAxis& axis )
{
	float low  = FLT_MAX;
	float high = -FLT_MAX;
	for( const ShownCurve& entry : shown )
	{
		for( int frame = 0; frame <= axis.endFrame; ++frame )
		{
			const float value = entry.curve->Sample( axis.GetTime( frame ) );
			low               = Min( low, value );
			high              = Max( high, value );
		}
		for( const AnimationClip::Key& key : entry.curve->keys )
		{
			low  = Min( low, key.value );
			high = Max( high, key.value );
		}
	}
	if( low > high )
	{
		low  = 0.0f;
		high = 1.0f;
	}
	const float margin = Max( ( high - low ) * 0.1f, 0.5f );
	m_CurveRangeMin    = low - margin;
	m_CurveRangeMax    = high + margin;
}

void AnimationPanel::DrawCurveGraph( const AnimationClip& clip, u32 bone )
{
	const double                  frameRate = m_Model.GetSource().animationLib.frameRate;
	const std::vector<ShownCurve> shown     = GetShownCurves( clip, bone );
	const ImVec2                  origin    = ImGui::GetCursorScreenPos();
	const ImVec2                  size( Max( ImGui::GetContentRegionAvail().x, 100.0f ), Max( ImGui::GetContentRegionAvail().y, 60.0f ) );
	const ImVec2                  end( origin.x + size.x, origin.y + size.y );

	// Note: The range of values doesn't change while something is dragged
	GraphAxes axes;
	axes.time = GetTimeAxis( clip, origin.x + ImGui::GetFontSize() * 4.0f, end.x - 10.0f );
	if( m_CurveDrag == CurveDrag::None )
	{
		FitCurveRange( shown, axes.time );
	}
	axes.top             = origin.y + ImGui::GetFontSize() + 6.0f;
	axes.bottom          = end.y - 6.0f;
	axes.minValue        = m_CurveRangeMin;
	axes.maxValue        = m_CurveRangeMax;
	axes.pixelsPerSecond = axes.time.GetWidth() / static_cast<float>( axes.time.endFrame / frameRate );

	ImGui::InvisibleButton( "##Graph", size );
	const KeyHandles handles = GetKeyHandles( clip, axes );
	if( ImGui::IsItemActivated() )
	{
		StartCurveDrag( shown, axes, handles );
	}
	if( ImGui::IsItemActive() )
	{
		DragCurve( clip, axes, handles );
	}
	if( ImGui::IsItemDeactivated() )
	{
		m_CurveDrag = CurveDrag::None;
	}

	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddRectFilled( origin, end, ImGui::GetColorU32( ImGuiCol_FrameBg ) );
	drawList->PushClipRect( origin, end, true );

	const int step = GetFrameStep( axes.time.GetWidth() / static_cast<float>( axes.time.endFrame ) );
	for( int frame = 0; frame <= axes.time.endFrame; frame += step )
	{
		DrawFrameLine( frame, axes.time.GetX( frame ), axes.top, axes.bottom, origin.y + 2.0f );
	}

	constexpr int kValueSteps = 4;
	for( int line = 0; line <= kValueSteps; ++line )
	{
		const float value     = axes.minValue + ( axes.maxValue - axes.minValue ) * static_cast<float>( line ) / static_cast<float>( kValueSteps );
		const float y         = axes.GetY( value );
		char        label[32] = {};
		std::snprintf( label, sizeof( label ), "%.3g", value );
		drawList->AddLine( ImVec2( axes.time.left, y ), ImVec2( axes.time.right, y ), ImGui::GetColorU32( ImGuiCol_Border ) );
		drawList->AddText( ImVec2( origin.x + 4.0f, y - ImGui::GetFontSize() * 0.5f ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), label );
	}

	for( const ShownCurve& entry : shown )
	{
		DrawCurve( entry, axes );
	}
	DrawHandle( handles.key, handles.arriving );
	DrawHandle( handles.key, handles.leaving );
	DrawTimeHandle( origin.y, axes.bottom, axes.time.GetX( m_Time * frameRate ) );
	drawList->PopClipRect();
}

AnimationPanel::KeyHandles AnimationPanel::GetKeyHandles( const AnimationClip& clip, const GraphAxes& axes ) const
{
	KeyHandles                  handles;
	const AnimationClip::Curve* curve = FindCurve( clip, m_SelectedCurve );
	if( curve == nullptr || m_SelectedKey < 0 )
		return handles;

	const u64 index = static_cast<u64>( m_SelectedKey );
	handles.key     = axes.GetPoint( curve->keys[index] );
	if( index > 0 && CurveOperations::GetInterpolation( *curve, index - 1 ) == AnimationClip::Key::kCubic )
	{
		handles.arriving = axes.GetHandle( handles.key, curve->GetArrivingSlope( index ), -1.0f );
	}
	if( index + 1 < curve->keys.size() && CurveOperations::GetInterpolation( *curve, index ) == AnimationClip::Key::kCubic )
	{
		handles.leaving = axes.GetHandle( handles.key, curve->GetLeavingSlope( index ), 1.0f );
	}
	return handles;
}

void AnimationPanel::StartCurveDrag( const std::vector<ShownCurve>& shown, const GraphAxes& axes, const KeyHandles& handles )
{
	constexpr float kHandleReach = 7.0f;
	constexpr float kKeyReach    = 6.0f;

	// Note: A click on the ruler at the top always moves the time
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	m_CurveDrag        = CurveDrag::Time;
	if( mouse.y < axes.top )
		return;

	if( handles.arriving.has_value() && IsNear( mouse, *handles.arriving, kHandleReach ) )
	{
		m_CurveDrag = CurveDrag::ArrivingHandle;
		return;
	}
	if( handles.leaving.has_value() && IsNear( mouse, *handles.leaving, kHandleReach ) )
	{
		m_CurveDrag = CurveDrag::LeavingHandle;
		return;
	}

	// Note: When several are near the mouse, picks the last one, which is drawn over the others
	for( const ShownCurve& entry : shown )
	{
		for( u64 i = 0; i < entry.curve->keys.size(); ++i )
		{
			if( IsNear( mouse, axes.GetPoint( entry.curve->keys[i] ), kKeyReach ) )
			{
				m_SelectedCurve = entry.ref;
				m_SelectedKey   = static_cast<int>( i );
				m_CurveDrag     = CurveDrag::Key;
			}
		}
	}
}

void AnimationPanel::DragCurve( const AnimationClip& clip, const GraphAxes& axes, const KeyHandles& handles )
{
	m_bPlaying         = false;
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	const int    frame = axes.time.GetNearestFrame( mouse.x );
	if( m_CurveDrag == CurveDrag::Time )
	{
		GoToFrame( frame );
		return;
	}

	const AnimationClip::Curve* curve = FindCurve( clip, m_SelectedCurve );
	if( curve == nullptr || m_SelectedKey < 0 )
		return;

	if( m_CurveDrag != CurveDrag::Key )
	{
		DragHandle( *curve, axes, handles );
		return;
	}

	const u64   index = static_cast<u64>( m_SelectedKey );
	const i64   time  = axes.time.GetTime( frame );
	const float value = axes.GetValueAt( mouse.y );
	EditSelectedCurve( "Move Key", true, [index, time, value]( AnimationClip::Curve& edited ) { return CurveOperations::MoveKey( edited, index, time, value ); } );
	GoToFrame( frame );
}

void AnimationPanel::DragHandle( const AnimationClip::Curve& curve, const GraphAxes& axes, const KeyHandles& handles )
{
	// Note: The handle can't go to the other side of the key
	const ImVec2 mouse     = ImGui::GetIO().MousePos;
	const u64    index     = static_cast<u64>( m_SelectedKey );
	const bool   bArriving = m_CurveDrag == CurveDrag::ArrivingHandle;
	const float  across    = bArriving ? Min( mouse.x - handles.key.x, -1.0f ) : Max( mouse.x - handles.key.x, 1.0f );
	const float  slope     = ( handles.key.y - mouse.y ) / axes.GetPixelsPerValue() / ( across / axes.pixelsPerSecond );

	// Note: The slope on the other side also changes, unless they are broken
	const bool bBroken  = ( curve.keys[index].flags & AnimationClip::Key::kTangentBreak ) != 0;
	float      arriving = slope;
	float      leaving  = slope;
	if( bBroken && bArriving )
	{
		leaving = static_cast<float>( curve.GetLeavingSlope( index ) );
	}
	else if( bBroken )
	{
		arriving = static_cast<float>( curve.GetArrivingSlope( index ) );
	}
	EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationClip::Curve& edited ) {
		CurveOperations::SetSlopes( edited, index, arriving, leaving );
		return true;
	} );
}

void AnimationPanel::DrawCurve( const ShownCurve& shown, const GraphAxes& axes ) const
{
	constexpr float kPointDistance = 3.0f;
	constexpr float kKeyHalfSize   = 3.0f;

	const bool          bSelected = shown.ref == m_SelectedCurve;
	const ImU32         color     = GetAxisColor( shown.ref.axis, bSelected );
	ImDrawList*         drawList  = ImGui::GetWindowDrawList();
	std::vector<ImVec2> points;
	for( float x = axes.time.left; x <= axes.time.right; x += kPointDistance )
	{
		points.push_back( ImVec2( x, axes.GetY( shown.curve->Sample( axes.time.GetTime( axes.time.GetFrameAt( x ) ) ) ) ) );
	}
	drawList->AddPolyline( points.data(), static_cast<int>( points.size() ), color, ImDrawFlags_None, bSelected ? 2.0f : 1.0f );

	for( u64 i = 0; i < shown.curve->keys.size(); ++i )
	{
		const ImVec2 at           = axes.GetPoint( shown.curve->keys[i] );
		const bool   bSelectedKey = bSelected && static_cast<int>( i ) == m_SelectedKey;
		drawList->AddRectFilled( ImVec2( at.x - kKeyHalfSize, at.y - kKeyHalfSize ), ImVec2( at.x + kKeyHalfSize, at.y + kKeyHalfSize ), bSelectedKey ? ImGui::GetColorU32( kColorAccentBright ) : color );
	}
}
