#include "testHelpers.h"

#include "testComponents.h"

#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/components/modelComponent.h>
#include <app/editor/levelEditor.h>
#include <core/gfx/renderer/renderer.h>
#include <core/platform/input.h>

#include <imgui.h>

namespace
{
class EditorTests : public testing::Test
{
protected:
	void SetUp() override { ASSERT_TRUE( App::GetSession().Init( "", "", "" ) ); }
	void TearDown() override { App::GetSession().Shutdown(); }

	Level* GetSessionLevel() { return App::GetSession().GetCurrentLevel(); }
};

} // namespace

TEST( EditorDefaultsTests, EditorIsDisabledByDefault )
{
	const AppConfig config;

	EXPECT_FALSE( config.editor.enabled );
	EXPECT_FALSE( config.editor.docked );
}

TEST( EditorDefaultsTests, WindowScaleIsOneWithoutAWindow )
{
	const Window window;

	EXPECT_FLOAT_EQ( window.GetContentScale(), 1.0f );
}

TEST( EditorDefaultsTests, AppRunsUntilClosedByDefault )
{
	const AppConfig config;

	EXPECT_EQ( config.maxFrames, 0u );
}

namespace
{
class ToolEditor : public EditorShell
{
public:
	using EditorShell::EditorShell;

	bool GetGizmoTarget( ScaledTransform& outTransform ) const override
	{
		outTransform = m_Target;
		return true;
	}

	void SetGizmoTarget( const ScaledTransform& transform ) override { m_Target = transform; }

	ScaledTransform m_Target;
};
} // namespace

TEST( EditorDefaultsTests, TheLevelEditorIsUsedWithoutAFactory )
{
	const AppConfig config;

	EXPECT_FALSE( static_cast<bool>( config.createEditorFn ) );
	EXPECT_EQ( App::GetEditor(), nullptr );
}

TEST( EditorDefaultsTests, AppsCanSupplyTheirOwnEditor )
{
	AppConfig config;
	config.editor.gizmoMode = GizmoMode::Rotate;
	config.createEditorFn   = []( const EditorConfig& editorConfig ) -> unique<EditorShell> {
		return new_unique<ToolEditor>( editorConfig );
	};

	const unique<EditorShell> editor = config.createEditorFn( config.editor );
	ASSERT_NE( editor, nullptr );
	EXPECT_EQ( editor->GetGizmo().GetMode(), GizmoMode::Rotate );
	EXPECT_NE( dynamic_cast<const ToolEditor*>( editor.get() ), nullptr );
}

TEST( EditorDefaultsTests, TheLevelEditorIsAnEditorShell )
{
	LevelEditor  levelEditor( EditorConfig{ true, true } );
	EditorShell& shell = levelEditor;

	EXPECT_TRUE( shell.DisplaysRenderTarget() );
}

TEST( EditorDefaultsTests, OnlyTheLevelEditorWaitsToPlay )
{
	EXPECT_FALSE( LevelEditor().StartsPlaying() );
	EXPECT_TRUE( ToolEditor().StartsPlaying() );
}

TEST( EditorDefaultsTests, FloatingEditorLeavesTheGameInTheWindow )
{
	const LevelEditor editor( EditorConfig{ true, false } );

	EXPECT_FALSE( editor.DisplaysRenderTarget() );
}

TEST( EditorDefaultsTests, DockedEditorDisplaysTheGameInItsViewport )
{
	const LevelEditor editor( EditorConfig{ true, true } );

	EXPECT_TRUE( editor.DisplaysRenderTarget() );
}

TEST( EditorDefaultsTests, GizmoStartsInSelectionMode )
{
	const EditorConfig config;
	const LevelEditor  editor( config );

	EXPECT_EQ( config.gizmoMode, GizmoMode::Selection );
	EXPECT_EQ( editor.GetGizmo().GetMode(), GizmoMode::Selection );
}

TEST( EditorDefaultsTests, GizmoStartsInTheConfiguredMode )
{
	EditorConfig config;
	config.gizmoMode = GizmoMode::Translate;

	const LevelEditor editor( config );

	EXPECT_EQ( editor.GetGizmo().GetMode(), GizmoMode::Translate );
}

TEST( EditorDefaultsTests, GizmoModeCanChange )
{
	LevelEditor editor;

	editor.GetGizmo().SetMode( GizmoMode::Scale );

	EXPECT_EQ( editor.GetGizmo().GetMode(), GizmoMode::Scale );
}

TEST( EditorDefaultsTests, GizmoStartsInWorldSpace )
{
	const EditorConfig config;
	const LevelEditor  editor( config );

	EXPECT_EQ( config.gizmoSpace, GizmoSpace::World );
	EXPECT_EQ( editor.GetGizmo().GetSpace(), GizmoSpace::World );
}

TEST( EditorDefaultsTests, GizmoStartsInTheConfiguredSpace )
{
	EditorConfig config;
	config.gizmoSpace = GizmoSpace::Local;

	const LevelEditor editor( config );

	EXPECT_EQ( editor.GetGizmo().GetSpace(), GizmoSpace::Local );
}

TEST( EditorDefaultsTests, GizmoSpaceCanChange )
{
	LevelEditor editor;

	editor.GetGizmo().SetSpace( GizmoSpace::Local );

	EXPECT_EQ( editor.GetGizmo().GetSpace(), GizmoSpace::Local );
}

TEST( RendererCameraTests, NoCameraWithoutARegisteredOne )
{
	const Renderer renderer;

	EXPECT_EQ( renderer.GetCamera(), nullptr );
}

TEST( RendererReferencesTests, OnlyAnEditorNeedsTheOneForPicking )
{
	Renderer                      renderer;
	std::vector<ResourceRefBase*> references;
	renderer.GetReferences( references );
	ASSERT_EQ( references.size(), 1u );
	EXPECT_EQ( references[0]->GetName(), "shadow" );
	EXPECT_EQ( references[0]->GetResourceTypeId(), GetTypeId<Shader>() );

	references.clear();
	renderer.Editor_GetReferences( references );
	ASSERT_EQ( references.size(), 1u );
	EXPECT_EQ( references[0]->GetName(), "pick" );
	EXPECT_EQ( references[0]->GetResourceTypeId(), GetTypeId<Shader>() );
}

TEST( RendererDrawModeTests, StartsLitAndCanChange )
{
	Renderer renderer;
	EXPECT_EQ( renderer.GetDrawMode(), DrawMode::Lit );

	renderer.SetDrawMode( DrawMode::Normals );
	EXPECT_EQ( renderer.GetDrawMode(), DrawMode::Normals );
}

TEST( RendererDrawModeTests, AlphaTestStartsOnAndCanBeTurnedOff )
{
	Renderer renderer;
	EXPECT_TRUE( renderer.IsAlphaTestEnabled() );

	renderer.SetAlphaTestEnabled( false );
	EXPECT_FALSE( renderer.IsAlphaTestEnabled() );
}

TEST( EditorDefaultsTests, NoLevelMeansNoSelection )
{
	LevelEditor editor;

	EXPECT_EQ( editor.GetLevel(), nullptr );
	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
}

namespace
{
class ClickableLevelEditor : public LevelEditor
{
public:
	using LevelEditor::DrawViewportOverlay;
	using LevelEditor::OnViewportPicked;
};
} // namespace

TEST_F( EditorTests, ClickingAModelSelectsItsEntity )
{
	Entity*                house = GetSessionLevel()->CreateEntity( "House" );
	shared<ModelComponent> model = house->AddComponent<ModelComponent>();
	GetSessionLevel()->CreateEntity( "Other" );

	ClickableLevelEditor editor;
	editor.OnViewportPicked( PickResult{ model.get(), 1234 }, Vec2( 10.0f, 20.0f ) );

	EXPECT_EQ( editor.GetSelectedEntity(), house );
}

TEST_F( EditorTests, ClickingEmptySpaceClearsTheSelection )
{
	Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	ClickableLevelEditor editor;
	editor.SelectEntity( entity );
	editor.OnViewportPicked( PickResult{}, Vec2( 10.0f, 20.0f ) );

	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
}

TEST_F( EditorTests, TheSelectionStaysThroughStop )
{
	GetSessionLevel()->RemoveEntity( GetSessionLevel()->CreateEntity( "Removed" )->GetId() );
	const Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	LevelEditor editor;
	editor.SelectEntity( entity );
	ASSERT_TRUE( App::GetSession().Play() );
	ASSERT_TRUE( App::GetSession().Editor_Stop() );

	ASSERT_NE( editor.GetSelectedEntity(), nullptr );
	EXPECT_EQ( editor.GetSelectedEntity()->GetName(), "Entity" );
}

TEST_F( EditorTests, ANewLevelStopsTheGame )
{
	LevelEditor editor;
	ASSERT_TRUE( App::GetSession().Play() );
	editor.NewLevel();

	EXPECT_EQ( App::GetSession().GetPlayState(), PlayState::Stopped );
}

TEST_F( EditorTests, GetLevelReturnsTheSessionLevel )
{
	LevelEditor editor;

	EXPECT_EQ( editor.GetLevel(), GetSessionLevel() );
}

TEST_F( EditorTests, NothingIsSelectedByDefault )
{
	GetSessionLevel()->CreateEntity( "Entity" );

	LevelEditor editor;

	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
}

TEST_F( EditorTests, SelectEntityRemembersTheEntity )
{
	Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	LevelEditor editor;
	editor.SelectEntity( entity );

	EXPECT_EQ( editor.GetSelectedEntity(), entity );
}

TEST_F( EditorTests, SelectingNullClearsTheSelection )
{
	Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	LevelEditor editor;
	editor.SelectEntity( entity );
	editor.SelectEntity( nullptr );

	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
}

TEST_F( EditorTests, RemovingTheSelectedEntityClearsTheSelection )
{
	Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	LevelEditor editor;
	editor.SelectEntity( entity );
	ASSERT_TRUE( GetSessionLevel()->RemoveEntity( entity->GetId() ) );

	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
}

TEST_F( EditorTests, GetEntitiesListsEntitiesInCreationOrder )
{
	Entity* first  = GetSessionLevel()->CreateEntity( "First" );
	Entity* second = GetSessionLevel()->CreateEntity( "Second" );

	LevelEditor                        editor;
	const std::vector<unique<Entity>>& entities = editor.GetLevel()->GetEntities();

	ASSERT_EQ( entities.size(), 2u );
	EXPECT_EQ( entities[0].get(), first );
	EXPECT_EQ( entities[1].get(), second );
}

TEST( InputCaptureTests, CapturedKeysAndButtonsReportAsUp )
{
	Input::SetCaptured( true, true );

	EXPECT_TRUE( Input::IsKeyUp( eInputKeys::W ) );
	EXPECT_FALSE( Input::IsKeyDown( eInputKeys::W ) );
	EXPECT_TRUE( Input::IsMouseButtonUp( eInputMouseButtons::RIGHT ) );
	EXPECT_FALSE( Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) );
	EXPECT_FALSE( Input::IsMouseMoving() );

	// Note: Every test shares Input, so this puts it back
	Input::SetCaptured( false, false );
}

TEST( EditorLevelTests, OpenLevelClearsTheSelection )
{
	ScopedTempDir directory;
	{
		Level saved;
		saved.CreateEntity( "Other" );
		ASSERT_TRUE( saved.Editor_SaveAs( directory.PathTo( "testOther.lvl" ) ) );
	}

	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;
	editor.SelectEntity( App::GetSession().GetCurrentLevel()->CreateEntity( "Selected" ) );

	EXPECT_TRUE( editor.OpenLevel( "testOther" ) );
	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );

	App::GetSession().Shutdown();
}

TEST( EditorLevelTests, FailedOpenKeepsTheSelection )
{
	ScopedTempDir directory;
	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	Entity* entity = App::GetSession().GetCurrentLevel()->CreateEntity( "Selected" );

	LevelEditor editor;
	editor.SelectEntity( entity );

	EXPECT_FALSE( editor.OpenLevel( "missing" ) );
	EXPECT_EQ( editor.GetSelectedEntity(), entity );

	App::GetSession().Shutdown();
}

TEST( EditorLevelTests, SaveLevelAsAddsTheLevelExtension )
{
	ScopedTempDir directory;
	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;

	EXPECT_TRUE( editor.SaveLevelAs( "testNamed" ) );
	EXPECT_TRUE( std::filesystem::exists( directory.PathTo( "levels/testNamed.lvl" ) ) );

	App::GetSession().Shutdown();
}

TEST( EditorLevelTests, SaveLevelAsKeepsAnExistingExtension )
{
	ScopedTempDir directory;
	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;

	EXPECT_TRUE( editor.SaveLevelAs( "testNamed.lvl" ) );
	EXPECT_TRUE( std::filesystem::exists( directory.PathTo( "levels/testNamed.lvl" ) ) );
	EXPECT_FALSE( std::filesystem::exists( directory.PathTo( "levels/testNamed.lvl.lvl" ) ) );

	App::GetSession().Shutdown();
}

TEST( EditorLevelTests, SaveLevelNeedsANameForNewLevels )
{
	ScopedTempDir directory;
	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;

	EXPECT_FALSE( editor.SaveLevel() );

	App::GetSession().Shutdown();
}

namespace
{
// Note: The play buttons in an ImGui without a window, clicked with a simulated mouse
class PlayButtonTests : public EditorTests
{
protected:
	void SetUp() override
	{
		EditorTests::SetUp();
		ImGui::CreateContext();
		ImGuiIO& io    = ImGui::GetIO();
		io.DisplaySize = ImVec2( m_Size.x, m_Size.y );
		io.IniFilename = nullptr;
		io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
		DrawFrame();
	}

	void TearDown() override
	{
		ImGui::DestroyContext();
		EditorTests::TearDown();
	}

	bool DrawFrame()
	{
		ImGui::NewFrame();
		ImGui::SetNextWindowPos( ImVec2( 0.0f, 0.0f ) );
		ImGui::SetNextWindowSize( ImVec2( m_Size.x, m_Size.y ) );
		ImGui::Begin( "Viewport", nullptr, ImGuiWindowFlags_NoDecoration );
		const bool bOver = m_Editor.DrawViewportOverlay( Vec2::V_Zero, m_Size );
		ImGui::End();
		ImGui::Render();
		return bOver;
	}

	// Note: 0 is Play or Stop, 1 is Pause and 2 is Step
	void Click( int button )
	{
		const float spacing = 4.0f;
		ClickAt( m_Size.x * 0.5f + ( static_cast<float>( button ) - 1.0f ) * ( GetButtonSize() + spacing ) );
	}

	// Note: The modes are in the order of GizmoMode, and then goes the space
	void ClickGizmo( int button )
	{
		const float margin  = 8.0f;
		const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
		ClickAt( margin + GetButtonSize() * 0.5f + static_cast<float>( button ) * ( GetButtonSize() + spacing ) );
	}

	void ClickAt( float x )
	{
		ImGuiIO& io = ImGui::GetIO();
		io.AddMousePosEvent( x, 18.0f );
		DrawFrame();
		io.AddMouseButtonEvent( 0, true );
		EXPECT_TRUE( DrawFrame() );
		io.AddMouseButtonEvent( 0, false );
		DrawFrame();
	}

	// Note: The height of the text plus the padding of the toolbar
	static float GetButtonSize() { return ImGui::GetFontSize() + 10.0f; }

	static PlayState GetState() { return App::GetSession().GetPlayState(); }

	const Vec2 m_Size = Vec2( 800.0f, 600.0f );

	ClickableLevelEditor m_Editor;
};
} // namespace

TEST_F( PlayButtonTests, PlayTurnsIntoStop )
{
	Click( 0 );
	EXPECT_EQ( GetState(), PlayState::Playing );
	Click( 0 );
	EXPECT_EQ( GetState(), PlayState::Stopped );
}

TEST_F( PlayButtonTests, PauseTurnsIntoResume )
{
	Click( 0 );
	Click( 1 );
	EXPECT_EQ( GetState(), PlayState::Paused );
	Click( 1 );
	EXPECT_EQ( GetState(), PlayState::Playing );
}

TEST_F( PlayButtonTests, StepAdvancesThePausedGame )
{
	const HealthComponent& health = *GetSessionLevel()->CreateEntity( "Entity" )->AddComponent<HealthComponent>();
	Click( 0 );
	Click( 1 );
	Click( 2 );
	App::GetSession().Update();

	EXPECT_EQ( health.updateCount, 1 );
	EXPECT_EQ( GetState(), PlayState::Paused );
}

TEST_F( PlayButtonTests, OnlyPlayWorksWhileStopped )
{
	for( const int button : { 1, 2 } )
	{
		Click( button );
		EXPECT_EQ( GetState(), PlayState::Stopped );
	}
}

TEST_F( PlayButtonTests, AwayFromTheButtonsTheMouseIsTheGames )
{
	ImGui::GetIO().AddMousePosEvent( 400.0f, 300.0f );
	DrawFrame();
	EXPECT_FALSE( DrawFrame() );
}

TEST_F( PlayButtonTests, GizmoButtonsPickTheModeAndSpace )
{
	for( const GizmoMode mode : { GizmoMode::Scale, GizmoMode::Rotate, GizmoMode::Translate, GizmoMode::Selection } )
	{
		ClickGizmo( static_cast<int>( mode ) );
		EXPECT_EQ( m_Editor.GetGizmo().GetMode(), mode );
	}

	ClickGizmo( 4 );
	EXPECT_EQ( m_Editor.GetGizmo().GetSpace(), GizmoSpace::Local );
	ClickGizmo( 4 );
	EXPECT_EQ( m_Editor.GetGizmo().GetSpace(), GizmoSpace::World );
}

namespace
{
// Note: The camera is at the origin and looks along -Z
class EntityIconTests : public EditorTests
{
protected:
	void SetUp() override
	{
		EditorTests::SetUp();
		Create<FreeCameraComponent>( Vec3::V_Zero );
	}

	template <typename T>
	Entity* Create( const Vec3& position )
	{
		Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );
		entity->SetPosition( position );
		entity->AddComponent<T>();
		return entity;
	}

	static constexpr rect kSize    = { 800, 600 };
	const Vec2            m_Middle = Vec2( 400.0f, 300.0f );

	ClickableLevelEditor m_Editor;
};
} // namespace

TEST_F( EntityIconTests, LightsAndOtherCamerasHaveOne )
{
	const Entity* lamp   = Create<PointLightComponent>( Vec3( 0.0f, 0.0f, -5.0f ) );
	const Entity* sun    = Create<DirectionalLightComponent>( Vec3( 0.0f, 0.0f, -9.0f ) );
	const Entity* camera = Create<FreeCameraComponent>( Vec3( 0.0f, 0.0f, -7.0f ) );
	Create<HealthComponent>( Vec3( 0.0f, 0.0f, -3.0f ) );

	// Note: The farthest icon goes first. The camera in use and the entity without a light or camera have none
	const std::vector<LevelEditor::EntityIcon> icons = m_Editor.FindEntityIcons( kSize );
	ASSERT_EQ( icons.size(), 3u );
	EXPECT_EQ( icons[0].entity, sun );
	EXPECT_EQ( icons[0].icon, EditorIcon::Sun );
	EXPECT_EQ( icons[1].entity, camera );
	EXPECT_EQ( icons[1].icon, EditorIcon::Camera );
	EXPECT_EQ( icons[2].entity, lamp );
	EXPECT_EQ( icons[2].icon, EditorIcon::PointLight );
	EXPECT_NEAR( icons[2].pixel.x, m_Middle.x, 1e-2f );
	EXPECT_NEAR( icons[2].pixel.y, m_Middle.y, 1e-2f );
}

TEST_F( EntityIconTests, AModelOrBeingBehindTheCameraHidesIt )
{
	Create<PointLightComponent>( Vec3( 0.0f, 0.0f, -5.0f ) )->AddComponent<ModelComponent>();
	Create<PointLightComponent>( Vec3( 0.0f, 0.0f, 5.0f ) );

	EXPECT_TRUE( m_Editor.FindEntityIcons( kSize ).empty() );
}

TEST_F( EntityIconTests, TheyHideWhileTheGamePlays )
{
	Create<PointLightComponent>( Vec3( 0.0f, 0.0f, -5.0f ) );

	ASSERT_TRUE( App::GetSession().Play() );
	EXPECT_TRUE( m_Editor.FindEntityIcons( kSize ).empty() );
	App::GetSession().Pause();
	EXPECT_EQ( m_Editor.FindEntityIcons( kSize ).size(), 1u );
}

TEST_F( EntityIconTests, AClickTakesTheNearestUnderIt )
{
	const Entity* nearest = Create<PointLightComponent>( Vec3( 0.0f, 0.0f, -5.0f ) );
	Create<PointLightComponent>( Vec3( 0.0f, 0.0f, -9.0f ) );

	EXPECT_EQ( m_Editor.FindEntityIconAt( m_Middle, kSize ), nearest );
	EXPECT_EQ( m_Editor.FindEntityIconAt( m_Middle + Vec2( 10.0f, 0.0f ), kSize ), nearest );
	EXPECT_EQ( m_Editor.FindEntityIconAt( m_Middle + Vec2( 40.0f, 0.0f ), kSize ), nullptr );
}
