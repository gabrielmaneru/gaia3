#include "stateMachineScene.h"

#include <app/components/animationComponent.h>
#include <app/scene/entity.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/skeleton.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>

namespace
{
constexpr float kTopSpeed = 5.0f;

// Note: What it does by itself: stands, walks, runs, stops and stands again, with a jump while it runs and another one standing
constexpr float kPeriod      = 15.0f;
constexpr float kJumpTimes[] = { 7.0f, 12.5f };

float GetSpeedAt( float time )
{
	constexpr float kWalksAt = 1.5f;
	constexpr float kRunsAt  = 5.0f;
	constexpr float kStopsAt = 9.5f;
	if( time < kWalksAt || time >= kStopsAt )
		return 0.0f;

	return time < kRunsAt ? 1.4f : 4.0f;
}

// Note: The boxes from left to right
constexpr const char* kStates[]   = { "stand", "move", "jump", "fall", "land" };
constexpr int         kStateCount = 5;

int FindBox( const std::string& state )
{
	for( int i = 0; i < kStateCount; ++i )
	{
		if( state == kStates[i] )
			return i;
	}
	return -1;
}

// Note: From the top of a box to the top of another, with only a share of it filled
void DrawArrow( const ImVec2& start, const ImVec2& end, float rise, float share, float thickness )
{
	constexpr int kPieces = 32;

	std::vector<ImVec2> points;
	for( int i = 0; i <= kPieces; ++i )
	{
		const float along = static_cast<float>( i ) / static_cast<float>( kPieces );
		points.push_back( ImVec2( start.x + ( end.x - start.x ) * along, start.y - rise * 4.0f * along * ( 1.0f - along ) ) );
	}

	ImDrawList* drawList = ImGui::GetBackgroundDrawList();
	const ImU32 empty    = PackColor( Color::V_White.WithAlpha( 0.3f ) );
	const ImU32 full     = PackColor( Color::V_Orange );
	const int   filled   = static_cast<int>( share * static_cast<float>( kPieces ) );
	drawList->AddPolyline( points.data(), kPieces + 1, empty, ImDrawFlags_None, thickness );
	drawList->AddPolyline( points.data(), filled + 1, full, ImDrawFlags_None, thickness );

	const float size = thickness * 2.5f;
	drawList->AddTriangleFilled( ImVec2( end.x - size, end.y - size ), ImVec2( end.x + size, end.y - size ), ImVec2( end.x, end.y + size * 0.5f ), share >= 1.0f ? full : empty );
}
} // namespace

StateMachineScene::StateMachineScene()
{
	LabSetup& states     = AddSetup( "State machine", "It only knows its speed, when it jumps and whether it is on the ground. The states choose the clips." );
	states.view.target   = Vec3( 0.0f, 0.85f, 0.0f );
	states.view.distance = 4.2f;
	states.view.yaw      = 125.0f;
	states.view.pitch    = -8.0f;
	states.shadowSize    = 8.0f;
	SetHelp( "To stop it first slows down to a walk, and waits until its feet are next to each other. The arrow is empty meanwhile." );
}

void StateMachineScene::Build()
{
	Clear();
	AddFloor();
	m_FootPoints = FindFootPoints();
	m_Animation  = AddHumanoid( "Humanoid", Vec3::V_Zero );
	m_Animation->SetStateMachine( "humanoid" );

	// Note: Shows the pose also while it is paused
	m_Animation->Update( 0.0f );
}

void StateMachineScene::Clear()
{
	EntityScene::Clear();
	m_bJumps        = false;
	m_Time          = 0.0f;
	m_Height        = 0.0f;
	m_UpSpeed       = 0.0f;
	m_FloorSpeed    = 0.0f;
	m_FloorDistance = 0.0f;
	m_bKeepsSpeed   = false;
	m_State.clear();
	m_LastState.clear();
	m_FootPoints.clear();
	m_FootPlaces.clear();
	m_Slides.clear();
	m_SlideDistance = 0.0f;
	m_SlideTime     = 0.0f;
	m_Animation     = nullptr;
}

const AnimStateMachinePlayer& StateMachineScene::GetPlayer() const
{
	return m_Animation->GetStatePlayer();
}

void StateMachineScene::Update()
{
	if( GetPlayer().GetState() == nullptr )
		return;

	if( GetPlayer().GetState()->name != m_State )
	{
		m_LastState = m_State;
		m_State     = GetPlayer().GetState()->name;
	}

	const float frameTime = GetFrameTime();
	if( frameTime > 0.0f )
	{
		if( m_bByItself )
		{
			const float last = m_Time;
			m_Time           = fmodf( m_Time + frameTime, kPeriod );
			m_Speed          = GetSpeedAt( m_Time );
			for( const float jumpTime : kJumpTimes )
			{
				m_bJumps = m_bJumps || ( last < jumpTime && m_Time >= jumpTime );
			}
		}
		MoveFloor( frameTime );
		MeasureSlide( frameTime );
		MoveHumanoid( frameTime );
	}

	constexpr float kLineSpace = 0.5f;
	DrawFloorLines( kLineSpace, fmodf( m_FloorDistance, kLineSpace ) );
	DrawStates();
}

void StateMachineScene::MoveHumanoid( float frameTime )
{
	constexpr float kGravity   = 9.8f;
	constexpr float kJumpSpeed = 3.2f;

	m_UpSpeed -= kGravity * frameTime;
	m_Height += m_UpSpeed * frameTime;
	if( m_Height <= 0.0f )
	{
		m_Height  = 0.0f;
		m_UpSpeed = 0.0f;
	}
	m_Animation->GetOwner()->SetPosition( Vec3::V_Up * Scalar( m_Height ) );
	m_Animation->SetParameter( "speed", m_Speed );
	m_Animation->SetParameter( "bGrounded", m_Height == 0.0f );

	// Note: It goes up from the next frame, which is also when the state machine reads the trigger
	if( m_bJumps && m_Height == 0.0f )
	{
		m_Animation->SetTrigger( "jump" );
		m_UpSpeed = kJumpSpeed;
	}
	m_bJumps = false;
}

void StateMachineScene::MoveFloor( float frameTime )
{
	// Note: After landing it also waits for the fade, as the clips of the air count as a speed of 0
	if( m_State == "jump" || m_State == "fall" )
	{
		m_bKeepsSpeed = true;
	}
	else if( m_State != "move" || GetPlayer().GetCrossfade().GetClipCount() == 1 )
	{
		m_bKeepsSpeed = false;
	}
	if( !m_bKeepsSpeed )
	{
		m_FloorSpeed = GetPlayer().GetGroundSpeed();
	}
	m_FloorDistance += m_FloorSpeed * frameTime;
}

void StateMachineScene::MeasureSlide( float frameTime )
{
	constexpr float  kGround          = 0.005f;
	constexpr float  kSecondsPerSlide = 1.0f / 60.0f;
	constexpr size_t kMaxSlides       = 240;

	const Skeleton* skeleton = m_Animation->GetOwner()->GetSkeleton();
	if( skeleton == nullptr || skeleton->IsEmpty() || m_FootPoints.empty() )
		return;

	std::vector<Vec3> places;
	u32               lowest = 0;
	for( const FootPoint& point : m_FootPoints )
	{
		places.push_back( TransformPoint( skeleton->GetObjectMatrix( point.bone ), point.position ) );
		if( places.back().y < places[lowest].y )
		{
			lowest = static_cast<u32>( places.size() ) - 1;
		}
	}

	if( !m_FootPlaces.empty() && m_Height == 0.0f && places[lowest].y < kGround )
	{
		const Vec3 moved = places[lowest] - m_FootPlaces[lowest];
		m_SlideDistance += hypotf( moved.x, moved.z - m_FloorSpeed * frameTime );
	}
	m_FootPlaces = places;

	// Note: So the graph covers the same time at any frame rate
	m_SlideTime += frameTime;
	if( m_SlideTime < kSecondsPerSlide )
		return;

	m_Slides.push_back( m_SlideDistance / m_SlideTime * 100.0f );
	m_SlideDistance = 0.0f;
	m_SlideTime     = 0.0f;
	if( m_Slides.size() > kMaxSlides )
	{
		m_Slides.erase( m_Slides.begin() );
	}
}

void StateMachineScene::DrawStates() const
{
	const float  unit = ImGui::GetFontSize();
	const ImVec2 size( unit * 6.0f, unit * 2.2f );
	const float  gap      = unit * 2.0f;
	const float  width    = size.x * kStateCount + gap * ( kStateCount - 1 );
	const ImVec2 corner   = ImGui::GetMainViewport()->Pos;
	const ImVec2 view     = ImGui::GetMainViewport()->Size;
	const float  left     = corner.x + ( view.x - width ) * 0.5f;
	const float  top      = corner.y + view.y - size.y - unit * 2.0f;
	const auto   getTopFn = [&]( int box ) { return ImVec2( left + ( size.x + gap ) * static_cast<float>( box ) + size.x * 0.5f, top - unit * 0.4f ); };

	ImDrawList* drawList = ImGui::GetBackgroundDrawList();
	for( int i = 0; i < kStateCount; ++i )
	{
		const bool   bCurrent = m_State == kStates[i];
		const ImVec2 start( left + ( size.x + gap ) * static_cast<float>( i ), top );
		const ImVec2 end( start.x + size.x, start.y + size.y );
		const ImVec2 textSize = ImGui::CalcTextSize( kStates[i] );
		drawList->AddRectFilled( start, end, PackColor( bCurrent ? Color::V_Orange : Color::V_Charcoal.WithAlpha( 0.8f ) ), unit * 0.4f );
		drawList->AddText( ImVec2( start.x + ( size.x - textSize.x ) * 0.5f, start.y + ( size.y - textSize.y ) * 0.5f ), PackColor( bCurrent ? Color::V_Black : Color::V_White ), kStates[i] );
	}

	// Note: The one that waits goes first, and otherwise the last one stays until the next
	int                   from    = FindBox( m_LastState );
	int                   to      = FindBox( m_State );
	const Crossfade&      fade    = GetPlayer().GetCrossfade();
	float                 share   = fade.GetClipShare( fade.GetClipCount() - 1 );
	const AnimTransition* waiting = GetPlayer().GetWaitingTransition();
	if( waiting != nullptr )
	{
		from  = to;
		to    = FindBox( GetPlayer().GetData()->states[waiting->to].name );
		share = 0.0f;
	}
	if( from >= 0 && to >= 0 && from != to )
	{
		DrawArrow( getTopFn( from ), getTopFn( to ), unit * 2.0f, share, unit * 0.25f );
	}
}

void StateMachineScene::DrawWindow()
{
	if( ImGui::SliderFloat( "Speed", &m_Speed, 0.0f, kTopSpeed, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_bByItself = false;
	}
	if( ImGui::Button( "Jump" ) )
	{
		m_bByItself = false;
		m_bJumps    = true;
	}
	ImGui::SameLine();
	if( ImGui::Checkbox( "By itself", &m_bByItself ) )
	{
		m_Time = 0.0f;
	}
	ImGui::SameLine();
	if( ImGui::Button( "Start again (F5)" ) )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void StateMachineScene::DrawDetails()
{
	const AnimStateMachineData* data = GetPlayer().GetData();
	if( data == nullptr )
		return;

	for( u32 i = 0; i < data->parameters.size(); ++i )
	{
		const AnimParameter& parameter = data->parameters[i];
		const float          value     = GetPlayer().GetParameterValue( i );
		if( parameter.type == AnimParameterType::Bool )
		{
			ImGui::Text( "%s: %s", parameter.name.c_str(), value != 0.0f ? "yes" : "no" );
		}
		else
		{
			ImGui::Text( "%s: %.2f", parameter.name.c_str(), value );
		}
	}
	ImGui::Text( "floor: %.2f m/s", m_FloorSpeed );

	ImGui::Text( "slide: %.0f cm/s", m_Slides.empty() ? 0.0f : m_Slides.back() );

	constexpr float kTopSlide = 200.0f;
	constexpr float kHeight   = 80.0f;
	ImGui::PlotLines( "##Slide", m_Slides.data(), static_cast<int>( m_Slides.size() ), 0, nullptr, 0.0f, kTopSlide, ImVec2( ImGui::GetContentRegionAvail().x, kHeight ) );
	ImGui::SetItemTooltip( "How fast the foot on the ground slides over it, in cm/s. Running has some of it, when a foot lands and when it leaves" );
}
