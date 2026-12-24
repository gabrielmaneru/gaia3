#include "labEditor.h"

#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/editor/editorStyle.h>
#include <app/scene/level.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/framebuffer.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/geometry/raycast.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/platform/window.h>
#include <core/system/log.h>
#include <core/utils/color.h>

#include <GLFW/glfw3.h>
#include <imgui.h>

#include <cfloat>
#include <charconv>
#include <string_view>
#include <utility>

namespace
{
// Note: For a display at 100%
constexpr float kWindowMargin = 10.0f;
constexpr float kScenesWidth  = 260.0f;

struct LabArguments
{
	// Note: With 0 the lab runs until its window closes
	u64 maxFrames = 0;

	u32  scene = 0;
	u32  setup = 0;
	bool bAll  = false;
};

template <typename T>
bool ReadNumber( std::string_view text, T& outNumber )
{
	const auto [parsedEnd, errorCode] = std::from_chars( text.data(), text.data() + text.size(), outNumber );
	return errorCode == std::errc() && parsedEnd == text.data() + text.size();
}

LabArguments ParseArguments( int argc, char** argv )
{
	LabArguments arguments;
	for( int i = 1; i < argc; ++i )
	{
		const std::string_view argument = argv[i];
		const std::string_view value    = i + 1 < argc ? argv[i + 1] : "";
		if( argument == "-frames" )
		{
			if( !ReadNumber( value, arguments.maxFrames ) )
			{
				GAIA_WARN( "Lab: invalid frame count {}, running until closed", value );
				arguments.maxFrames = 0;
			}
			++i;
		}
		else if( argument == "-scene" )
		{
			if( !ReadNumber( value, arguments.scene ) )
			{
				GAIA_WARN( "Lab: invalid scene {}, opening the first", value );
				arguments.scene = 0;
			}
			++i;
		}
		else if( argument == "-setup" )
		{
			if( !ReadNumber( value, arguments.setup ) )
			{
				GAIA_WARN( "Lab: invalid setup {}, opening the first", value );
				arguments.setup = 0;
			}
			++i;
		}
		else if( argument == "-all" )
		{
			arguments.bAll = true;
		}
		else
		{
			GAIA_WARN( "Lab: unknown argument {}", argument );
		}
	}
	return arguments;
}
} // namespace

LabEditor::LabEditor( const EditorConfig& config, const std::vector<LabSceneMakerFn>& sceneMakerFns )
    : EditorShell( config ), m_SceneMakerFns( sceneMakerFns )
{
	for( const LabSceneMakerFn& makeScene : m_SceneMakerFns )
	{
		m_Scenes.push_back( makeScene() );
	}
}

void LabEditor::DrawMenus()
{
	DrawGizmoMenu();
	if( ImGui::BeginMenu( "Help" ) )
	{
		ImGui::TextUnformatted( "Left click a shape or near a cross: select it" );
		ImGui::TextUnformatted( "Gizmo: move the selected shape" );
		ImGui::TextUnformatted( "Right drag: orbit" );
		ImGui::TextUnformatted( "Middle drag: pan" );
		ImGui::TextUnformatted( "Wheel: zoom" );
		ImGui::TextUnformatted( "Left and right arrows: previous and next setup" );
		ImGui::TextUnformatted( "Q, W, E and R: hide the gizmo, move, rotate and scale" );
		ImGui::TextUnformatted( "F5: start again" );
		ImGui::TextUnformatted( "V: wireframe on or off, in a scene with models" );
		ImGui::EndMenu();
	}
}

void LabEditor::DrawPanels()
{
	if( m_bOpeningAll )
	{
		UpdateOpenAll();
	}
	if( !ImGui::GetIO().WantCaptureKeyboard )
	{
		UpdateKeys();
	}

	DrawScenesWindow();
	DrawSceneWindow();
	DrawGizmoButtons();

	// Note: Taking a handle that is moving stops it, so it can be moved by hand
	LabScene& scene = GetScene();
	if( GetGizmo().IsInUse() && scene.GetSelected() != LabScene::kNoHandle && scene.GetHandles()[scene.GetSelected()].pathFn )
	{
		scene.SetAnimated( false );
	}

	// Note: Without a limit, the handles would jump after a frame that took long
	constexpr float kLongestFrame = 0.1f;
	scene.MoveHandles( Min( ImGui::GetIO().DeltaTime, kLongestFrame ) );
	scene.Update();
	DrawHandles();
}

void LabEditor::UpdateKeys()
{
	if( ImGui::IsKeyPressed( ImGuiKey_LeftArrow ) )
	{
		OpenPrevious();
	}
	if( ImGui::IsKeyPressed( ImGuiKey_RightArrow ) )
	{
		OpenNext();
	}
	if( ImGui::IsKeyPressed( ImGuiKey_F5, false ) )
	{
		GetScene().StartAgain();
	}
	if( GetScene().HasModels() && ImGui::IsKeyPressed( ImGuiKey_V, false ) )
	{
		GetScene().SetWireframe( !GetScene().IsWireframe() );
	}

	const std::pair<ImGuiKey, GizmoMode> gizmoKeys[] = { { ImGuiKey_Q, GizmoMode::Selection }, { ImGuiKey_W, GizmoMode::Translate }, { ImGuiKey_E, GizmoMode::Rotate }, { ImGuiKey_R, GizmoMode::Scale } };
	for( const auto& [key, mode] : gizmoKeys )
	{
		if( ImGui::IsKeyPressed( key, false ) )
		{
			GetGizmo().SetMode( mode );
		}
	}
}

void LabEditor::OpenNext()
{
	const u32 next = GetScene().GetSetup() + 1;
	if( next < GetScene().GetSetups().size() )
	{
		OpenScene( m_Current, next );
	}
	else if( m_Current + 1 < m_Scenes.size() )
	{
		OpenScene( m_Current + 1 );
	}
}

void LabEditor::OpenPrevious()
{
	if( GetScene().GetSetup() > 0 )
	{
		OpenScene( m_Current, GetScene().GetSetup() - 1 );
	}
	else if( m_Current > 0 )
	{
		OpenScene( m_Current - 1, static_cast<u32>( m_Scenes[m_Current - 1]->GetSetups().size() - 1 ) );
	}
}

bool LabEditor::IsLast() const
{
	return m_Current + 1 == m_Scenes.size() && GetScene().GetSetup() + 1 == GetScene().GetSetups().size();
}

void LabEditor::OpenAll()
{
	OpenScene( 0 );
	m_bOpeningAll = true;
	m_ShownFrames = 0;
}

void LabEditor::UpdateOpenAll()
{
	constexpr int kFrames = 5;

	++m_ShownFrames;
	if( m_ShownFrames == kFrames )
	{
		GetScene().SetShowsDetails( true );
		GetScene().SetWireframe( !GetScene().IsWireframe() );
	}
	if( m_ShownFrames < kFrames * 2 )
		return;

	GetScene().SetShowsDetails( false );
	m_ShownFrames = 0;
	if( IsLast() )
	{
		m_bOpeningAll = false;
		GAIA_INFO( "Lab: every setup was opened" );
		glfwSetWindowShouldClose( App::GetWindow().GetWindowHandle(), GLFW_TRUE );
		return;
	}
	OpenNext();
}

bool LabEditor::GetGizmoTarget( ScaledTransform& outTransform ) const
{
	const u32 selected = GetScene().GetSelected();
	if( selected == LabScene::kNoHandle )
		return false;

	outTransform = GetScene().GetHandles()[selected].transform;
	return true;
}

void LabEditor::SetGizmoTarget( const ScaledTransform& transform )
{
	const u32 selected = GetScene().GetSelected();
	if( selected != LabScene::kNoHandle )
	{
		GetScene().GetHandle( selected ).transform = transform;
	}
}

void LabEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	if( camera == nullptr )
		return;

	const float    pickRadius     = 30.0f * GetDisplayScale();
	const rect     target         = App::GetRenderer().GetRenderTarget().GetSize();
	const Matrix44 viewProjection = camera->GetProjectionMatrix( GetViewportSize() ) * camera->GetViewMatrix();

	// Note: The renderer doesn't know the shapes, which are only debug drawing. So this looks for the nearest one with a ray
	Ray ray;
	if( MakeScreenRay( viewProjection, pixel, Vec2( static_cast<float>( target.x ), static_cast<float>( target.y ) ), ray ) )
	{
		u32    picked = LabScene::kNoHandle;
		RayHit nearest;
		for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
		{
			RayHit hit;
			if( GetScene().IsHandleShown( i ) && GetScene().RaycastHandle( i, ray, hit ) && ( picked == LabScene::kNoHandle || hit.distance < nearest.distance ) )
			{
				picked  = i;
				nearest = hit;
			}
		}
		if( picked != LabScene::kNoHandle )
		{
			GetScene().SetSelected( picked );
			return;
		}
		GetScene().OnClicked( ray );
	}

	// Note: When no shape was hit, picks the nearest handle on the screen within a radius, for the handles without a shape
	u32   picked       = LabScene::kNoHandle;
	float pickedDistSq = pickRadius * pickRadius;
	for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
	{
		const Vec4 clip = viewProjection * Vec4( GetScene().GetHandles()[i].transform.position, 1.0f );
		if( clip.w <= 0.0f || !GetScene().IsHandleShown( i ) )
			continue;

		// Note: From -1..1 with y up to pixels from the top left
		const Vec2  onScreen( ( clip.x / clip.w + 1.0f ) * 0.5f * static_cast<float>( target.x ), ( 1.0f - clip.y / clip.w ) * 0.5f * static_cast<float>( target.y ) );
		const float distSq = onScreen.DistanceSq( pixel );
		if( distSq < pickedDistSq )
		{
			picked       = i;
			pickedDistSq = distSq;
		}
	}
	GetScene().SetSelected( picked );
}

float LabEditor::GetTallestWindow() const
{
	return static_cast<float>( GetViewportSize().y ) - GetMenuBarHeight() - 2.0f * kWindowMargin * GetDisplayScale();
}

bool LabEditor::DrawSceneEntry( const char* name, bool bHasSetups, bool bOpen ) const
{
	// Note: The open one has its setup selected instead, when it has several. So it doesn't look selected while it is pressed either
	ImGui::PushID( name );
	ImGui::PushStyleColor( ImGuiCol_HeaderActive, ImGui::GetStyleColorVec4( bHasSetups ? ImGuiCol_HeaderHovered : ImGuiCol_HeaderActive ) );
	const ImVec2 start    = ImGui::GetCursorScreenPos();
	const bool   bClicked = ImGui::Selectable( "##entry", bOpen && !bHasSetups );
	ImGui::PopStyleColor();
	ImGui::PopID();

	const float size  = ImGui::GetFontSize();
	const ImU32 color = ImGui::GetColorU32( ImGuiCol_Text );
	ImGui::GetWindowDrawList()->AddText( ImVec2( start.x + size, start.y ), color, name );
	if( bHasSetups )
	{
		// Note: An arrow that points down when it is open. A tree of ImGui would turn it a frame before its setups are there
		const float  half = size * 0.25f;
		const ImVec2 center( start.x + size * 0.4f, start.y + size * 0.5f );
		if( bOpen )
		{
			ImGui::GetWindowDrawList()->AddTriangleFilled( ImVec2( center.x - half, center.y - half * 0.8f ), ImVec2( center.x + half, center.y - half * 0.8f ), ImVec2( center.x, center.y + half * 0.8f ), color );
		}
		else
		{
			ImGui::GetWindowDrawList()->AddTriangleFilled( ImVec2( center.x - half * 0.8f, center.y - half ), ImVec2( center.x + half * 0.8f, center.y ), ImVec2( center.x - half * 0.8f, center.y + half ), color );
		}
	}
	return bClicked;
}

void LabEditor::DrawScenesWindow()
{
	const float scale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( kWindowMargin * scale, GetMenuBarHeight() + kWindowMargin * scale ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowSizeConstraints( ImVec2( kScenesWidth * scale, 0.0f ), ImVec2( kScenesWidth * scale, GetTallestWindow() ) );
	if( ImGui::Begin( "Scenes", nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		// Note: Opened after the list, as it changes what the list draws
		u32 scene = m_Current;
		u32 setup = GetScene().GetSetup();
		for( u32 i = 0; i < m_Scenes.size(); ++i )
		{
			const std::vector<LabSetup>& setups = m_Scenes[i]->GetSetups();
			if( DrawSceneEntry( m_Scenes[i]->GetName(), setups.size() > 1, i == m_Current ) && i != m_Current )
			{
				scene = i;
				setup = 0;
			}
			if( i != m_Current || setups.size() == 1 )
				continue;

			ImGui::Indent();
			for( u32 j = 0; j < setups.size(); ++j )
			{
				if( DrawSceneEntry( setups[j].name, false, j == GetScene().GetSetup() ) )
				{
					setup = j;
				}
			}
			ImGui::Unindent();
		}

		ImGui::Separator();
		ImGui::BeginDisabled( m_Current == 0 && GetScene().GetSetup() == 0 );
		const bool bPrevious = ImGui::Button( "Previous" );
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled( IsLast() );
		const bool bNext = ImGui::Button( "Next" );
		ImGui::EndDisabled();
		ImGui::SameLine();
		const bool bReload = ImGui::Button( "Reload" );
		ImGui::SetItemTooltip( "Opens it again, with the settings it starts with" );

		if( scene != m_Current || setup != GetScene().GetSetup() )
		{
			OpenScene( scene, setup );
		}
		else if( bPrevious )
		{
			OpenPrevious();
		}
		else if( bNext )
		{
			OpenNext();
		}
		else if( bReload )
		{
			ReloadScene();
		}
	}
	ImGui::End();
}

void LabEditor::DrawSceneWindow()
{
	constexpr float kWidth = 360.0f;

	// Note: On the right, so it can grow without covering the list. The width is fixed for the texts to wrap
	const float scale = GetDisplayScale();
	const float right = static_cast<float>( GetViewportSize().x ) - kWindowMargin * scale;
	ImGui::SetNextWindowPos( ImVec2( right, GetMenuBarHeight() + kWindowMargin * scale ), ImGuiCond_FirstUseEver, ImVec2( 1.0f, 0.0f ) );
	ImGui::SetNextWindowSizeConstraints( ImVec2( kWidth * scale, 0.0f ), ImVec2( kWidth * scale, GetTallestWindow() ) );
	if( ImGui::Begin( "Scene", nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		LabScene&       scene = GetScene();
		const LabSetup& setup = scene.GetSetups()[scene.GetSetup()];
		ImGui::SeparatorText( setup.name );
		ImGui::TextWrapped( "%s", setup.description );
		if( setup.help[0] != 0 )
		{
			ImGui::TextDisabled( "More about it" );
			if( ImGui::BeginItemTooltip() )
			{
				ImGui::PushTextWrapPos( kWidth * scale );
				ImGui::TextUnformatted( setup.help );
				ImGui::PopTextWrapPos();
				ImGui::EndTooltip();
			}
		}
		DrawSceneToggles();
		ImGui::Separator();

		// Note: Leaves half of the window for the names of the settings
		ImGui::PushItemWidth( ImGui::GetContentRegionAvail().x * 0.5f );
		scene.DrawWindow();
		if( scene.HasDetails() && scene.ShowsDetails() )
		{
			ImGui::SeparatorText( "Details" );
			scene.DrawDetails();
		}
		ImGui::PopItemWidth();
	}
	ImGui::End();
}

void LabEditor::DrawSceneToggles()
{
	LabScene& scene = GetScene();
	if( !scene.HasPaths() && !scene.HasModels() && !scene.HasDetails() )
		return;

	if( scene.HasPaths() )
	{
		bool bAnimated = scene.IsAnimated();
		if( ImGui::Checkbox( "Animate", &bAnimated ) )
		{
			scene.SetAnimated( bAnimated );
		}
		ImGui::SetItemTooltip( "Moves it by itself. Moving it with the gizmo turns this off" );
		ImGui::SameLine();
	}
	if( scene.HasModels() )
	{
		bool bWireframe = scene.IsWireframe();
		if( ImGui::Checkbox( "Wireframe", &bWireframe ) )
		{
			scene.SetWireframe( bWireframe );
		}
		ImGui::SetItemTooltip( "Shows the lines of the colliders. A collider without a model always shows them. V turns it on or off" );
		ImGui::SameLine();
	}
	if( scene.HasDetails() )
	{
		bool bDetails = scene.ShowsDetails();
		if( ImGui::Checkbox( "Details", &bDetails ) )
		{
			scene.SetShowsDetails( bDetails );
		}
		ImGui::SetItemTooltip( "The numbers and settings behind what is shown" );
		ImGui::SameLine();
	}
	ImGui::NewLine();
}

void LabEditor::DrawGizmoButtons()
{
	bool bAnyHandle = false;
	for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
	{
		bAnyHandle |= GetScene().IsHandleShown( i );
	}
	if( !bAnyHandle )
		return;

	const float scale = GetDisplayScale();
	const float left  = ( kWindowMargin * 2.0f + kScenesWidth ) * scale;
	ImGui::SetNextWindowPos( ImVec2( left, GetMenuBarHeight() + kWindowMargin * scale ) );
	EditorStyle::PushToolbarStyle( scale );
	if( ImGui::Begin( "Gizmo buttons", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing ) )
	{
		GetGizmo().DrawButtons( true );
	}
	ImGui::End();
	EditorStyle::PopToolbarStyle();
}

void LabEditor::DrawHandles()
{
	constexpr float kSize = 0.1f;
	for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
	{
		if( !GetScene().IsHandleShown( i ) )
			continue;

		const Vec3   position = GetScene().GetHandles()[i].transform.position;
		const Color& color    = i == GetScene().GetSelected() ? Color::V_Orange : Color::V_Gray;
		debugDraw::DrawLine( position - Vec3::V_Right * Scalar( kSize ), position + Vec3::V_Right * Scalar( kSize ), color, false );
		debugDraw::DrawLine( position - Vec3::V_Up * Scalar( kSize ), position + Vec3::V_Up * Scalar( kSize ), color, false );
		debugDraw::DrawLine( position - Vec3::V_Back * Scalar( kSize ), position + Vec3::V_Back * Scalar( kSize ), color, false );
	}
}

void LabEditor::OpenScene( u32 scene, u32 setup )
{
	GetScene().Close();
	m_Current = Min( scene, static_cast<u32>( m_Scenes.size() - 1 ) );
	GetScene().SetSetup( Min( setup, static_cast<u32>( GetScene().GetSetups().size() - 1 ) ) );
	OpenLevel();
	GetScene().Open();
}

void LabEditor::ReloadScene()
{
	const u32 setup = GetScene().GetSetup();
	GetScene().Close();
	m_Scenes[m_Current] = m_SceneMakerFns[m_Current]();
	GetScene().SetSetup( setup );
	OpenLevel();
	GetScene().Open();
}

void LabEditor::OpenLevel()
{
	// Note: The shadow map covers an area around the middle of the scene, large enough for all the scenes
	constexpr float kSunDistance  = 25.0f;
	constexpr float kShadowSize   = 40.0f;
	const Vec3      kSunDirection = Normalize( Vec3( -0.4f, -0.8f, -0.6f ) );

	Session& session = App::GetSession();
	session.Editor_NewLevel();
	session.Play();

	Level&         level = *session.GetCurrentLevel();
	const LabView& view  = GetScene().GetSetups()[GetScene().GetSetup()].view;
	level.CreateEntity( "Camera" )->AddComponent<OrbitCameraComponent>()->SetOrbit( view.target, view.distance, view.yaw, view.pitch );

	Entity* sun = level.CreateEntity( "Sun" );
	sun->SetPosition( -kSunDirection * Scalar( kSunDistance ) );
	sun->SetRotation( MakeLookAtQuat( kSunDirection, Vec3::V_Up ) );
	const shared<DirectionalLightComponent> light = sun->AddComponent<DirectionalLightComponent>();
	light->SetShadowSize( kShadowSize );
	light->SetShadowDepth( kSunDistance * 2.0f );

	// Note: A weak light from the other side, so the parts without sun can be seen
	constexpr float kFillIntensity = 0.25f;
	const Vec3      kFillDirection = Normalize( Vec3( 0.5f, -0.5f, 0.4f ) );

	// Note: As if the floor gave back some light, so the underside of a body can be seen
	constexpr float kFloorIntensity = 0.3f;
	const Vec3      kFloorDirection = Normalize( Vec3( 0.2f, 1.0f, -0.3f ) );

	auto addWeakLight = [&level]( const char* name, const Vec3& direction, float intensity ) {
		Entity* entity = level.CreateEntity( name );
		entity->SetRotation( MakeLookAtQuat( direction, Vec3::V_Up ) );
		const shared<DirectionalLightComponent> weakLight = entity->AddComponent<DirectionalLightComponent>();
		weakLight->SetIntensity( intensity );
		weakLight->SetCastShadows( false );
	};
	// Note: The same way as the sun but without shadows, so what is in the shadow isn't black
	constexpr float kShadeIntensity = 0.25f;

	addWeakLight( "Fill light", kFillDirection, kFillIntensity );
	addWeakLight( "Shade light", kSunDirection, kShadeIntensity );
	addWeakLight( "Floor light", kFloorDirection, kFloorIntensity );
}

int RunLab( const char* title, const std::vector<LabSceneMakerFn>& sceneMakerFns, int argc, char** argv )
{
	const LabArguments arguments = ParseArguments( argc, argv );

	AppConfig config;
	config.canvas     = { 2560, 1440 };
	config.title      = title;
	config.commonPath = GAIA3_ASSETS_PATH;
	config.extraPaths = { LABS_ASSETS_PATH };
	config.maxFrames  = arguments.maxFrames;

	config.editor.enabled   = true;
	config.editor.docked    = false;
	config.editor.gizmoMode = GizmoMode::Translate;
	config.createEditorFn   = [sceneMakerFns]( const EditorConfig& editorConfig ) -> unique<EditorShell> {
		return new_unique<LabEditor>( editorConfig, sceneMakerFns );
	};

	if( !App::Init( config ) )
		return 1;

	LabEditor* editor = static_cast<LabEditor*>( App::GetEditor() );
	if( arguments.bAll )
	{
		editor->OpenAll();
	}
	else
	{
		editor->OpenScene( arguments.scene, arguments.setup );
	}
	App::Run();
	editor->CloseScene();
	App::Shutdown();
	return 0;
}
