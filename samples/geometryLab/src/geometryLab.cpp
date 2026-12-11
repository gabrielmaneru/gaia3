#include "geometryLab.h"

#include "labShapes.h"
#include "scenes/boundingVolumeScene.h"
#include "scenes/bvhScene.h"
#include "scenes/closestPointScene.h"
#include "scenes/cullingScene.h"
#include "scenes/overlapScene.h"
#include "scenes/raycastScene.h"
#include "scenes/shapesScene.h"

#include <core/app.h>
#include <editor/debugDraw.h>
#include <gfx/color.h>
#include <gfx/framebuffer.h>
#include <gfx/renderer/renderer.h>
#include <math/geometry/raycast.h>
#include <platform/window.h>

#include <imgui.h>

#include <cfloat>

GeometryLab::GeometryLab( const EditorConfig& config )
    : EditorShell( config )
{
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<ShapesScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<ClosestPointScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<OverlapScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<RaycastScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<BoundingVolumeScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<BvhScene>(); } );
	m_SceneMakerFns.push_back( []() -> unique<LabScene> { return new_unique<CullingScene>(); } );
	for( const std::function<unique<LabScene>()>& makeScene : m_SceneMakerFns )
	{
		m_Scenes.push_back( makeScene() );
	}
}

void GeometryLab::DrawPanels()
{
	if( !ImGui::GetIO().WantCaptureKeyboard )
	{
		if( ImGui::IsKeyPressed( ImGuiKey_LeftArrow ) && m_Current > 0 )
		{
			SelectScene( m_Current - 1 );
		}
		if( ImGui::IsKeyPressed( ImGuiKey_RightArrow ) && m_Current + 1 < m_Scenes.size() )
		{
			SelectScene( m_Current + 1 );
		}
	}

	DrawScenesWindow();
	DrawSceneWindow();
	DrawHelpWindow();

	GetScene().Update();
	DrawHandles();
}

bool GeometryLab::GetGizmoTarget( Transform& outTransform ) const
{
	const u32 selected = GetScene().GetSelected();
	if( selected == LabScene::kNoHandle )
		return false;

	outTransform = GetScene().GetHandles()[selected].transform;
	return true;
}

void GeometryLab::SetGizmoTarget( const Transform& transform )
{
	const u32 selected = GetScene().GetSelected();
	if( selected != LabScene::kNoHandle )
	{
		GetScene().GetHandle( selected ).transform = transform;
	}
}

void GeometryLab::OnViewportPicked( const PickResult& result, Vec2 pixel )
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
			LabShape shape;
			RayHit   hit;
			if( GetScene().GetHandleShape( i, shape ) && RaycastLabShape( shape, GetScene().GetHandleMatrix( i ), ray, hit )
			    && ( picked == LabScene::kNoHandle || hit.distance < nearest.distance ) )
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

void GeometryLab::DrawScenesWindow()
{
	const float scale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * scale, 10.0f * scale ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowSize( ImVec2( 260.0f * scale, 0.0f ), ImGuiCond_FirstUseEver );
	if( ImGui::Begin( "Scenes" ) )
	{
		for( u32 i = 0; i < m_Scenes.size(); ++i )
		{
			if( ImGui::Selectable( m_Scenes[i]->GetName(), i == m_Current ) )
			{
				SelectScene( i );
			}
		}

		ImGui::Separator();
		ImGui::BeginDisabled( m_Current == 0 );
		if( ImGui::Button( "Previous" ) )
		{
			SelectScene( m_Current - 1 );
		}
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled( m_Current + 1 >= m_Scenes.size() );
		if( ImGui::Button( "Next" ) )
		{
			SelectScene( m_Current + 1 );
		}
		ImGui::EndDisabled();
		ImGui::SameLine();
		if( ImGui::Button( "Reload" ) )
		{
			ReloadScene();
		}

		ImGui::SeparatorText( "Gizmo" );
		GetGizmo().DrawMenuItems();
	}
	ImGui::End();
}

void GeometryLab::DrawSceneWindow()
{
	const float scale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * scale, 330.0f * scale ), ImGuiCond_FirstUseEver );
	// Note: A fixed width the description wraps to, and as tall as the current scene needs
	ImGui::SetNextWindowSizeConstraints( ImVec2( 360.0f * scale, 0.0f ), ImVec2( 360.0f * scale, FLT_MAX ) );
	if( ImGui::Begin( "Scene", nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		LabScene& scene = GetScene();
		ImGui::SeparatorText( scene.GetName() );
		ImGui::TextWrapped( "%s", scene.GetDescription() );

		const u32 selected = scene.GetSelected();
		ImGui::Text( "Selected: %s", selected == LabScene::kNoHandle ? "nothing" : scene.GetHandles()[selected].name.c_str() );

		ImGui::Separator();
		scene.DrawWindow();
	}
	ImGui::End();
}

void GeometryLab::DrawHelpWindow()
{
	const float  scale  = GetDisplayScale();
	const ImVec2 canvas = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos( ImVec2( canvas.x - 10.0f * scale, 10.0f * scale ), ImGuiCond_FirstUseEver, ImVec2( 1.0f, 0.0f ) );
	if( ImGui::Begin( "Help", nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		ImGui::TextUnformatted( "Left click a shape or near a cross: select it" );
		ImGui::TextUnformatted( "Gizmo: move the selected shape" );
		ImGui::TextUnformatted( "Right drag: orbit" );
		ImGui::TextUnformatted( "Middle drag: pan" );
		ImGui::TextUnformatted( "Wheel: zoom" );
		ImGui::TextUnformatted( "Left and right arrows: previous and next scene" );
	}
	ImGui::End();
}

void GeometryLab::DrawHandles()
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

void GeometryLab::SelectScene( u32 scene )
{
	m_Current = scene;
}

void GeometryLab::ReloadScene()
{
	m_Scenes[m_Current] = m_SceneMakerFns[m_Current]();
}
