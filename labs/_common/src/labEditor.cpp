#include "labEditor.h"

#include <gaia3.h>

#include <components/cameraComponent.h>
#include <components/lightComponent.h>
#include <editor/debugDraw.h>
#include <gfx/color.h>
#include <gfx/framebuffer.h>
#include <gfx/renderer/renderer.h>
#include <math/geometry/raycast.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>
#include <platform/window.h>
#include <scene/level.h>

#include <imgui.h>

#include <cfloat>
#include <charconv>
#include <string_view>

namespace
{
struct LabArguments
{
	// Note: 0 runs until the window closes
	u64 maxFrames = 0;

	u32 scene = 0;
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
		ImGui::TextUnformatted( "Left and right arrows: previous and next scene" );
		ImGui::TextUnformatted( "V: wireframe, solid or both, in a scene with models" );
		ImGui::EndMenu();
	}
}

void LabEditor::DrawPanels()
{
	if( !ImGui::GetIO().WantCaptureKeyboard )
	{
		if( ImGui::IsKeyPressed( ImGuiKey_LeftArrow ) && m_Current > 0 )
		{
			OpenScene( m_Current - 1 );
		}
		if( ImGui::IsKeyPressed( ImGuiKey_RightArrow ) && m_Current + 1 < m_Scenes.size() )
		{
			OpenScene( m_Current + 1 );
		}
	}

	DrawScenesWindow();
	DrawSceneWindow();

	GetScene().SetView( m_View );
	GetScene().Update();
	DrawHandles();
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

	// Note: The shapes are only debug drawing, so the click's ray picks the nearest shape it hits
	Ray ray;
	if( MakeScreenRay( viewProjection, pixel, Vec2( static_cast<float>( target.x ), static_cast<float>( target.y ) ), ray ) )
	{
		u32    picked = LabScene::kNoHandle;
		RayHit nearest;
		for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
		{
			RayHit hit;
			if( GetScene().RaycastHandle( i, ray, hit ) && ( picked == LabScene::kNoHandle || hit.distance < nearest.distance ) )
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

	// Note: Otherwise the handle nearest the click on screen, within a radius, for handles without a shape
	u32   picked       = LabScene::kNoHandle;
	float pickedDistSq = pickRadius * pickRadius;
	for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
	{
		const Vec4 clip = viewProjection * Vec4( GetScene().GetHandles()[i].transform.position, 1.0f );
		if( clip.w <= 0.0f )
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

void LabEditor::DrawScenesWindow()
{
	const float scale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * scale, GetMenuBarHeight() + 10.0f * scale ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowSize( ImVec2( 260.0f * scale, 0.0f ), ImGuiCond_FirstUseEver );
	if( ImGui::Begin( "Scenes" ) )
	{
		for( u32 i = 0; i < m_Scenes.size(); ++i )
		{
			if( ImGui::Selectable( m_Scenes[i]->GetName(), i == m_Current ) )
			{
				OpenScene( i );
			}
		}

		ImGui::Separator();
		ImGui::BeginDisabled( m_Current == 0 );
		if( ImGui::Button( "Previous" ) )
		{
			OpenScene( m_Current - 1 );
		}
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled( m_Current + 1 >= m_Scenes.size() );
		if( ImGui::Button( "Next" ) )
		{
			OpenScene( m_Current + 1 );
		}
		ImGui::EndDisabled();
		ImGui::SameLine();
		if( ImGui::Button( "Reload" ) )
		{
			ReloadScene();
		}
	}
	ImGui::End();
}

void LabEditor::DrawSceneWindow()
{
	const float scale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * scale, GetMenuBarHeight() + 220.0f * scale ), ImGuiCond_FirstUseEver );
	// Note: A fixed width the description wraps to, and as tall as the current scene needs
	ImGui::SetNextWindowSizeConstraints( ImVec2( 360.0f * scale, 0.0f ), ImVec2( 360.0f * scale, FLT_MAX ) );
	if( ImGui::Begin( "Scene", nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		LabScene& scene = GetScene();
		ImGui::SeparatorText( scene.GetName() );
		ImGui::TextWrapped( "%s", scene.GetDescription() );

		const u32 selected = scene.GetSelected();
		ImGui::Text( "Selected: %s", selected == LabScene::kNoHandle ? "nothing" : scene.GetHandles()[selected].name.c_str() );

		if( scene.HasModels() )
		{
			DrawViewSettings();
		}

		ImGui::Separator();
		scene.DrawWindow();
	}
	ImGui::End();
}

void LabEditor::DrawViewSettings()
{
	constexpr int kViewCount = 3;

	int view = static_cast<int>( m_View );
	ImGui::RadioButton( "Wireframe", &view, static_cast<int>( LabView::Wireframe ) );
	ImGui::SetItemTooltip( "The colliders' lines. V changes the view" );
	ImGui::SameLine();
	ImGui::RadioButton( "Solid", &view, static_cast<int>( LabView::Solid ) );
	ImGui::SetItemTooltip( "The models, lit. A collider without a model stays in wireframe. V changes the view" );
	ImGui::SameLine();
	ImGui::RadioButton( "Both", &view, static_cast<int>( LabView::Both ) );
	ImGui::SetItemTooltip( "The models with their colliders' lines over them. V changes the view" );
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_V, false ) )
	{
		view = ( view + 1 ) % kViewCount;
	}
	m_View = static_cast<LabView>( view );
}

void LabEditor::DrawHandles()
{
	constexpr float kSize = 0.1f;
	for( u32 i = 0; i < GetScene().GetHandles().size(); ++i )
	{
		const Vec3   position = GetScene().GetHandles()[i].transform.position;
		const Color& color    = i == GetScene().GetSelected() ? Color::V_Orange : Color::V_Gray;
		debugDraw::DrawLine( position - Vec3::V_Right * Scalar( kSize ), position + Vec3::V_Right * Scalar( kSize ), color, false );
		debugDraw::DrawLine( position - Vec3::V_Up * Scalar( kSize ), position + Vec3::V_Up * Scalar( kSize ), color, false );
		debugDraw::DrawLine( position - Vec3::V_Back * Scalar( kSize ), position + Vec3::V_Back * Scalar( kSize ), color, false );
	}
}

void LabEditor::OpenScene( u32 scene )
{
	GetScene().Close();
	m_Current = Min( scene, static_cast<u32>( m_Scenes.size() - 1 ) );
	OpenLevel();
	GetScene().Open();
}

void LabEditor::ReloadScene()
{
	GetScene().Close();
	m_Scenes[m_Current] = m_SceneMakerFns[m_Current]();
	OpenLevel();
	GetScene().Open();
}

void LabEditor::OpenLevel()
{
	// Note: Around the middle of every scene, and large enough for their shadows
	constexpr float kSunDistance  = 25.0f;
	constexpr float kShadowSize   = 40.0f;
	const Vec3      kSunDirection = Normalize( Vec3( -0.4f, -0.8f, -0.6f ) );

	Vec3  target   = Vec3::V_Zero;
	float distance = 12.0f;
	float yaw      = 25.0f;
	float pitch    = -25.0f;

	Session& session = App::GetSession();
	for( const shared<OrbitCameraComponent>& orbit : session.GetCurrentLevel()->GetComponents<OrbitCameraComponent>() )
	{
		target   = orbit->GetTarget();
		distance = orbit->GetDistance();
		yaw      = orbit->GetYaw();
		pitch    = orbit->GetPitch();
	}
	session.NewLevel();
	session.Play();

	Level& level = *session.GetCurrentLevel();
	level.CreateEntity( "Camera" )->AddComponent<OrbitCameraComponent>()->SetOrbit( target, distance, yaw, pitch );

	Entity* sun = level.CreateEntity( "Sun" );
	sun->SetPosition( -kSunDirection * Scalar( kSunDistance ) );
	sun->SetRotation( MakeLookAtQuat( kSunDirection, Vec3::V_Up ) );
	const shared<DirectionalLightComponent> light = sun->AddComponent<DirectionalLightComponent>();
	light->SetShadowSize( kShadowSize );
	light->SetShadowDepth( kSunDistance * 2.0f );

	// Note: A weak one from the other side, so what the sun doesn't reach can still be seen
	constexpr float kFillIntensity = 0.25f;
	const Vec3      kFillDirection = Normalize( Vec3( 0.5f, -0.5f, 0.4f ) );

	Entity* fill = level.CreateEntity( "Fill light" );
	fill->SetRotation( MakeLookAtQuat( kFillDirection, Vec3::V_Up ) );
	const shared<DirectionalLightComponent> fillLight = fill->AddComponent<DirectionalLightComponent>();
	fillLight->SetIntensity( kFillIntensity );
	fillLight->SetCastShadows( false );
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
	editor->OpenScene( arguments.scene );
	App::Run();
	editor->CloseScene();
	App::Shutdown();
	return 0;
}
