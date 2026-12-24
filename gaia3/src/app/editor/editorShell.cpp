#include "editorShell.h"

#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/editor/editorStyle.h>
#include <app/editor/inspector.h>
#include <core/gfx/framebuffer.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/mathHelpers.h>
#include <core/platform/input.h>
#include <core/system/log.h>

#include <glad/glad.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imgui_internal.h>

#include <string>

using namespace EditorStyle;

EditorShell::EditorShell( const EditorConfig& config )
    : m_Config( config ), m_Gizmo( config.gizmoMode, config.gizmoSpace )
{
}

bool EditorShell::Init( std::string_view commonPath )
{
	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ApplyEditorStyle();

	ImGuiIO& io = ImGui::GetIO();

	// Note: Without an ini file, the layout always starts as BuildDockLayout makes it
	io.IniFilename = nullptr;

	LoadEditorFont( commonPath );

	m_DisplayScale = App::GetWindow().GetContentScale();
	if( m_DisplayScale != 1.0f )
	{
		ImGuiStyle& style = ImGui::GetStyle();
		style.ScaleAllSizes( m_DisplayScale );
		style.FontScaleDpi = m_DisplayScale;
		m_Gizmo.ScaleStyle( m_DisplayScale );
	}

	if( m_Config.docked )
	{
		io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
	}

	// Note: Input::Init has to go before, as ImGui then forwards the GLFW callbacks to Input
	if( !ImGui_ImplGlfw_InitForOpenGL( App::GetWindow().GetWindowHandle(), true ) )
	{
		GAIA_ERROR( "Editor: failed to initialize the ImGui GLFW backend" );
		ImGui::DestroyContext();
		return false;
	}

	if( !ImGui_ImplOpenGL3_Init( "#version 460 core" ) )
	{
		GAIA_ERROR( "Editor: failed to initialize the ImGui OpenGL backend" );
		ImGui_ImplGlfw_Shutdown();
		ImGui::DestroyContext();
		return false;
	}

	m_ViewportSize = App::GetWindow().GetCanvas();

	debugDraw::SetTarget( &m_DebugDraw );
	if( !App::GetSession().GetResourceManager().Resolve( m_DebugDrawShader ) )
	{
		GAIA_ERROR( "Editor: the {} shader is not available, debug shapes are not drawn", m_DebugDrawShader.GetName() );
	}

	GAIA_INFO( "Editor: ImGui {}, {} layout, scale {}", ImGui::GetVersion(), m_Config.docked ? "docked" : "floating", m_DisplayScale );
	return true;
}

void EditorShell::Draw()
{
	ImGui_ImplOpenGL3_NewFrame();
	ImGui_ImplGlfw_NewFrame();
	ImGui::NewFrame();
	m_Gizmo.BeginFrame();

	if( m_bGameHoldsMouse && !ImGui::IsAnyMouseDown() )
	{
		m_bGameHoldsMouse = false;
		ImGui::GetIO().ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
	}

	DrawMenuBar();
	if( m_Config.docked )
	{
		DrawDockSpace();
		DrawViewport();
	}
	else
	{
		// Note: Without a Viewport panel, the Viewport is the part of the window that no ImGui window covers
		const rect canvas = App::GetWindow().GetCanvas();
		const Vec2 size( static_cast<float>( canvas.x ), static_cast<float>( canvas.y ) );
		m_ViewportSize     = canvas;
		m_bViewportHovered = !ImGui::GetIO().WantCaptureMouse;
		DrawViewportMarks( ImGui::GetBackgroundDrawList(), Vec2::V_Zero, size );
		DrawGizmo( Vec2::V_Zero, size );

		if( ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && m_bViewportHovered && !m_Gizmo.IsOver() && !m_Gizmo.IsInUse() )
		{
			const ImVec2 mouse = ImGui::GetMousePos();
			PickAt( Vec2::V_Zero, size, Vec2( mouse.x, mouse.y ) );
		}
	}

	DrawPanels();
	RenderDebugDraw();

	ImGui::Render();
	ImGui_ImplOpenGL3_RenderDrawData( ImGui::GetDrawData() );
}

void EditorShell::Shutdown()
{
	debugDraw::SetTarget( nullptr );
	m_DebugDraw.Destroy();
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
}

bool EditorShell::WantsMouse() const
{
	// Note: The game gets the mouse while it is over the Viewport, unless a gizmo is dragged
	return m_Gizmo.IsInUse() || ( ImGui::GetIO().WantCaptureMouse && !m_bViewportHovered && !m_bGameHoldsMouse );
}

bool EditorShell::WantsKeyboard() const
{
	// Note: While a button pressed in the Viewport is held, the game gets the keys too, like WASD with the right button
	return ImGui::GetIO().WantCaptureKeyboard && !m_bGameHoldsMouse;
}

void EditorShell::RenderDebugDraw()
{
	Renderer&           renderer = App::GetRenderer();
	const RenderCamera* camera   = renderer.GetCamera();
	if( camera == nullptr )
	{
		m_DebugDraw.Clear();
		return;
	}

	// Note: The render target still has the depth of the scene, so surfaces can hide the shapes that test depth
	const Framebuffer& target = renderer.GetRenderTarget();
	const rect         size   = target.GetSize();
	target.Bind();
	glViewport( 0, 0, size.x, size.y );
	m_DebugDraw.Render( camera->GetProjectionMatrix( size ) * camera->GetViewMatrix(), m_DebugDrawShader.GetPointer() );
	Framebuffer::Unbind();

	// Note: Without a Viewport panel the scene was already copied to the window, so this copies it again with the shapes
	if( !m_Config.docked )
	{
		renderer.PresentToWindow( App::GetWindow().GetCanvas() );
	}
}

bool EditorShell::DrawNamePrompt( const char* confirmLabel, char* name, u64 nameSize )
{
	if( ImGui::IsWindowAppearing() )
	{
		ImGui::SetKeyboardFocusHere();
	}

	Inspector::PropertyLabel( "Name" );
	const bool bConfirmed = ImGui::InputText( "##Name", name, nameSize, ImGuiInputTextFlags_EnterReturnsTrue );
	const bool bHasName   = name[0] != '\0';

	ImGui::BeginDisabled( !bHasName );
	const bool bConfirmPressed = ImGui::Button( confirmLabel );
	ImGui::EndDisabled();

	ImGui::SameLine();
	const bool bCancelPressed = ImGui::Button( "Cancel" );

	if( ( bConfirmed || bConfirmPressed ) && bHasName )
	{
		ImGui::CloseCurrentPopup();
		return true;
	}

	if( bCancelPressed )
	{
		ImGui::CloseCurrentPopup();
	}

	return false;
}

void EditorShell::DrawMenuBar()
{
	if( ImGui::BeginMainMenuBar() )
	{
		m_MenuBarHeight = ImGui::GetWindowHeight();
		DrawMenus();
		ImGui::EndMainMenuBar();
	}
}

void EditorShell::DrawMenus()
{
	DrawGizmoMenu();
	DrawSettingsMenu();
}

void EditorShell::DrawSettingsMenu()
{
	if( ImGui::BeginMenu( "Settings" ) )
	{
		DrawRenderSettings();
		DrawShadowSettings();
		DrawCameraSettings();
		ImGui::EndMenu();
	}
}

void EditorShell::DrawRenderSettings()
{
	ImGui::SeparatorText( "Draw Mode" );

	struct DrawModeItem
	{
		const char* label;
		DrawMode    mode;
	};

	constexpr DrawModeItem kDrawModeItems[] = {
	    { "Lit", DrawMode::Lit },
	    { "Normals", DrawMode::Normals },
	    { "Shadows", DrawMode::Shadows },
	    { "Roughness", DrawMode::Roughness },
	    { "Metallic", DrawMode::Metallic },
	    { "UVs", DrawMode::UVs },
	    { "Emissive", DrawMode::Emissive },
	};

	Renderer& renderer = App::GetRenderer();
	for( const DrawModeItem& item : kDrawModeItems )
	{
		if( ImGui::MenuItem( item.label, nullptr, renderer.GetDrawMode() == item.mode ) )
		{
			renderer.SetDrawMode( item.mode );
		}
	}

	ImGui::Separator();
	if( ImGui::MenuItem( "Alpha Test", nullptr, renderer.IsAlphaTestEnabled() ) )
	{
		renderer.SetAlphaTestEnabled( !renderer.IsAlphaTestEnabled() );
	}

	ImGui::SeparatorText( "Culling" );
	if( ImGui::MenuItem( "Frustum Culling", nullptr, renderer.IsCullingEnabled() ) )
	{
		renderer.SetCullingEnabled( !renderer.IsCullingEnabled() );
	}

	const CullStats& stats = renderer.Editor_GetCullStats();
	ImGui::TextDisabled( "Drawn %u, culled %u", stats.drawn, stats.culled );
	ImGui::TextDisabled( "Shadows drawn %u, culled %u", stats.shadowDrawn, stats.shadowCulled );

	ImGui::SeparatorText( "Draw List" );
	const DrawPassStats& mainStats   = renderer.Editor_GetDrawStats( DrawPass::Main );
	const DrawPassStats& shadowStats = renderer.Editor_GetDrawStats( DrawPass::Shadow );
	ImGui::TextDisabled( "Draws %u, shaders %u, materials %u", mainStats.draws, mainStats.shaderSwitches, mainStats.materialSwitches );
	ImGui::TextDisabled( "Shadow draws %u, materials %u", shadowStats.draws, shadowStats.materialSwitches );
}

void EditorShell::DrawShadowSettings()
{
	ImGui::SeparatorText( "Shadows" );
	ImGui::PushItemWidth( 120.0f * m_DisplayScale );

	Renderer&      renderer = App::GetRenderer();
	ShadowSettings settings = renderer.GetShadowSettings();
	Inspector::PropertyLabel( "Sun shadows" );
	bool bChanged = ImGui::Checkbox( "##SunShadows", &settings.bEnabled );

	// Note: Each step doubles the size and uses four times the memory
	Inspector::PropertyLabel( "Map size" );
	if( ImGui::BeginCombo( "##Map size", std::to_string( settings.mapSize ).c_str() ) )
	{
		for( const u32 size : { 1024u, 2048u, 4096u } )
		{
			if( ImGui::Selectable( std::to_string( size ).c_str(), settings.mapSize == size ) )
			{
				settings.mapSize = size;
				bChanged         = true;
			}
		}
		ImGui::EndCombo();
	}

	Inspector::PropertyLabel( "Depth bias" );
	bChanged |= ImGui::DragFloat( "##Depth bias", &settings.depthBias, 0.00001f, 0.0f, 0.01f, "%.5f", ImGuiSliderFlags_AlwaysClamp );
	Inspector::PropertyLabel( "Normal bias" );
	bChanged |= ImGui::DragFloat( "##Normal bias", &settings.normalBias, 0.05f, 0.0f, 10.0f, "%.2f texels", ImGuiSliderFlags_AlwaysClamp );

	ImGui::PopItemWidth();

	if( ImGui::Button( "Reset##Shadows" ) )
	{
		settings = ShadowSettings();
		bChanged = true;
	}

	if( bChanged )
	{
		renderer.SetShadowSettings( settings );
	}
}

void EditorShell::DrawCameraSettings()
{
	ImGui::SeparatorText( "Camera" );
	ImGui::PushItemWidth( 120.0f * m_DisplayScale );

	float linearSpeed = FreeCameraComponent::GetLinearSpeed();
	Inspector::PropertyLabel( "Linear speed" );
	if( ImGui::DragFloat( "##Linear speed", &linearSpeed, 0.001f, 0.001f, 10.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp ) )
	{
		FreeCameraComponent::SetLinearSpeed( linearSpeed );
	}

	float angularSpeed = FreeCameraComponent::GetAngularSpeed();
	Inspector::PropertyLabel( "Angular speed" );
	if( ImGui::DragFloat( "##Angular speed", &angularSpeed, 0.005f, 0.01f, 5.0f, "%.2f deg", ImGuiSliderFlags_AlwaysClamp ) )
	{
		FreeCameraComponent::SetAngularSpeed( angularSpeed );
	}

	ImGui::PopItemWidth();

	if( ImGui::Button( "Reset" ) )
	{
		FreeCameraComponent::SetLinearSpeed( FreeCameraComponent::kDefaultLinearSpeed );
		FreeCameraComponent::SetAngularSpeed( FreeCameraComponent::kDefaultAngularSpeed );
	}
}

void EditorShell::DrawDockSpace()
{
	const ImGuiViewport* viewport    = ImGui::GetMainViewport();
	const ImGuiID        dockspaceId = ImGui::GetID( "EditorDockSpace" );

	if( m_bDockLayoutPending )
	{
		m_bDockLayoutPending = false;

		ImGui::DockBuilderRemoveNode( dockspaceId );
		ImGui::DockBuilderAddNode( dockspaceId, ImGuiDockNodeFlags_DockSpace );
		ImGui::DockBuilderSetNodeSize( dockspaceId, viewport->WorkSize );

		u32 viewportNode = dockspaceId;
		BuildDockLayout( viewportNode );

		ImGui::DockBuilderDockWindow( kViewportWindow, viewportNode );
		ImGui::DockBuilderFinish( dockspaceId );
	}

	ImGui::DockSpaceOverViewport( dockspaceId, viewport, ImGuiDockNodeFlags_NoWindowMenuButton );
}

void EditorShell::DrawViewport()
{
	m_bViewportHovered = false;

	ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 0.0f, 0.0f ) );
	const bool bVisible = ImGui::Begin( kViewportWindow, nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar );
	ImGui::PopStyleVar();

	if( bVisible )
	{
		const ImVec2 position = ImGui::GetCursorScreenPos();
		const ImVec2 size     = ImGui::GetContentRegionAvail();

		// Note: A collapsed panel can have no size, and a render target needs at least one pixel
		m_ViewportSize     = rect{ Max( static_cast<int>( size.x ), 1 ), Max( static_cast<int>( size.y ), 1 ) };
		m_bViewportHovered = ImGui::IsWindowHovered();

		// Note: OpenGL textures start at the bottom left, so V is flipped
		const u32 texture = App::GetRenderer().GetRenderTarget().GetColorTexture();
		ImGui::Image( static_cast<ImTextureID>( texture ), size, ImVec2( 0.0f, 1.0f ), ImVec2( 1.0f, 0.0f ) );

		DrawViewportMarks( ImGui::GetWindowDrawList(), Vec2( position.x, position.y ), Vec2( size.x, size.y ) );
		m_Gizmo.UseCurrentWindow();
		DrawGizmo( Vec2( position.x, position.y ), Vec2( size.x, size.y ) );

		const bool bOverlayHovered = DrawViewportOverlay( Vec2( position.x, position.y ), Vec2( size.x, size.y ) );

		// Note: While the panel is resized, the image can still have the size of the last frame, so the click is scaled to it
		if( ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && m_bViewportHovered && !bOverlayHovered && !m_Gizmo.IsOver() && !m_Gizmo.IsInUse() && size.x > 0.0f && size.y > 0.0f )
		{
			const ImVec2 mouse = ImGui::GetMousePos();
			if( AllowsBoxSelect() )
			{
				m_bBoxPressed = true;
				m_bBoxDragged = false;
				m_BoxStart    = Vec2( mouse.x, mouse.y );
			}
			else
			{
				PickAt( Vec2( position.x, position.y ), Vec2( size.x, size.y ), Vec2( mouse.x, mouse.y ) );
			}
		}
		UpdateBoxSelect( Vec2( position.x, position.y ), Vec2( size.x, size.y ) );

		if( ImGui::IsMouseClicked( ImGuiMouseButton_Right ) && m_bViewportHovered && !bOverlayHovered && !m_Gizmo.IsInUse() && size.x > 0.0f && size.y > 0.0f )
		{
			const ImVec2 mouse = ImGui::GetMousePos();
			m_bContextPressed  = true;
			m_ContextStart     = Vec2( mouse.x, mouse.y );
		}
		UpdateContextClick( Vec2( position.x, position.y ), Vec2( size.x, size.y ) );

		// Note: NoMouse stops ImGui from using the mouse. Otherwise, releasing the button over a panel would open its context menu
		const bool bPressed = ImGui::IsMouseClicked( ImGuiMouseButton_Left ) || ImGui::IsMouseClicked( ImGuiMouseButton_Right ) || ImGui::IsMouseClicked( ImGuiMouseButton_Middle );
		if( bPressed && m_bViewportHovered && !bOverlayHovered && !m_Gizmo.IsInUse() )
		{
			m_bGameHoldsMouse = true;
			ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NoMouse;
		}
	}
	ImGui::End();
}

Vec2 EditorShell::ToTargetPixel( Vec2 position, Vec2 size, Vec2 screen ) const
{
	const rect target = App::GetRenderer().GetRenderTarget().GetSize();
	return Vec2( ( screen.x - position.x ) * static_cast<float>( target.x ) / size.x, ( screen.y - position.y ) * static_cast<float>( target.y ) / size.y );
}

void EditorShell::PickAt( Vec2 position, Vec2 size, Vec2 screen )
{
	// Note: In pixels at a 100% display
	constexpr float kPickRadius = 3.0f;
	const Vec2      pixel       = ToTargetPixel( position, size, screen );
	OnViewportPicked( App::GetRenderer().Editor_Pick( pixel, static_cast<int>( kPickRadius * m_DisplayScale ) ), pixel );
}

void EditorShell::UpdateBoxSelect( Vec2 position, Vec2 size )
{
	if( !m_bBoxPressed )
		return;

	// Note: Uses the engine's Input, as ImGui ignores the mouse while the Viewport holds it
	const Vec2 mouse( Input::GetMouseX(), Input::GetMouseY() );
	const Vec2 moved = mouse - m_BoxStart;
	m_bBoxDragged    = m_bBoxDragged || moved.LengthSq() > 16.0f * m_DisplayScale * m_DisplayScale;

	if( m_bBoxDragged )
	{
		ImDrawList*  drawList = ImGui::GetWindowDrawList();
		const ImVec2 from( Min( m_BoxStart.x, mouse.x ), Min( m_BoxStart.y, mouse.y ) );
		const ImVec2 to( Max( m_BoxStart.x, mouse.x ), Max( m_BoxStart.y, mouse.y ) );
		drawList->AddRectFilled( from, to, ImGui::GetColorU32( EditorStyle::WithAlpha( EditorStyle::kColorAccentBright, 0.15f ) ) );
		drawList->AddRect( from, to, ImGui::GetColorU32( EditorStyle::kColorAccentBright ) );
	}

	if( Input::IsMouseButtonDown( eInputMouseButtons::LEFT ) || size.x <= 0.0f || size.y <= 0.0f )
		return;

	m_bBoxPressed = false;
	if( m_bBoxDragged )
	{
		OnViewportBoxSelected( ToTargetPixel( position, size, m_BoxStart ), ToTargetPixel( position, size, mouse ) );
	}
	else
	{
		PickAt( position, size, m_BoxStart );
	}
}

void EditorShell::UpdateContextClick( Vec2 position, Vec2 size )
{
	if( !m_bContextPressed )
		return;

	// Note: Dragging the right button turns the camera, so it isn't a click
	const Vec2 mouse( Input::GetMouseX(), Input::GetMouseY() );
	if( ( mouse - m_ContextStart ).LengthSq() > 16.0f * m_DisplayScale * m_DisplayScale )
	{
		m_bContextPressed = false;
		return;
	}
	if( Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) || size.x <= 0.0f || size.y <= 0.0f )
		return;

	m_bContextPressed = false;
	OnViewportContextClicked( ToTargetPixel( position, size, m_ContextStart ), m_ContextStart );
}

void EditorShell::DrawGizmo( Vec2 position, Vec2 size )
{
	ScaledTransform     transform;
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	if( camera == nullptr || !GetGizmoTarget( transform ) )
		return;

	if( m_Gizmo.Manipulate( position, size, camera->GetViewMatrix(), camera->GetProjectionMatrix( m_ViewportSize ), transform ) )
	{
		SetGizmoTarget( transform );
	}
}
