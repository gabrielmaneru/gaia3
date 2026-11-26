#include "testHelpers.h"

#include "testComponents.h"

#include <components/modelComponent.h>
#include <core/app.h>
#include <editor/levelEditor.h>
#include <gfx/renderer.h>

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
// Note: An editor of its own, like a sample's tool, built on the shared shell
class ToolEditor : public EditorShell
{
public:
	using EditorShell::EditorShell;

	bool GetGizmoTarget( Transform& outTransform ) const override
	{
		outTransform = m_Target;
		return true;
	}

	void SetGizmoTarget( const Transform& transform ) override { m_Target = transform; }

	Transform m_Target;
};
} // namespace

TEST( EditorDefaultsTests, TheLevelEditorIsUsedWithoutAFactory )
{
	const AppConfig config;

	EXPECT_FALSE( static_cast<bool>( config.createEditor ) );
	EXPECT_EQ( App::GetEditor(), nullptr );
}

TEST( EditorDefaultsTests, AppsCanSupplyTheirOwnEditor )
{
	AppConfig config;
	config.editor.gizmoMode = GizmoMode::Rotate;
	config.createEditor     = []( const EditorConfig& editorConfig ) -> unique<EditorShell> {
		return new_unique<ToolEditor>( editorConfig );
	};

	const unique<EditorShell> editor = config.createEditor( config.editor );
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
	const LevelEditor       editor( config );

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
	const LevelEditor       editor( config );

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
// Note: The level editor with its pick hook reachable, as if the Viewport had been clicked
class ClickableLevelEditor : public LevelEditor
{
public:
	using LevelEditor::OnViewportPicked;
};
} // namespace

TEST_F( EditorTests, ClickingAModelSelectsItsEntity )
{
	Entity*                 sponza = GetSessionLevel()->CreateEntity( "Sponza" );
	shared<ModelComponent>  model  = sponza->AddComponent<ModelComponent>();
	GetSessionLevel()->CreateEntity( "Other" );

	ClickableLevelEditor editor;
	editor.OnViewportPicked( PickResult{ model.get(), 1234 }, Vec2( 10.0f, 20.0f ) );

	EXPECT_EQ( editor.GetSelectedEntity(), sponza );
}

TEST_F( EditorTests, ClickingEmptySpaceClearsTheSelection )
{
	Entity* entity = GetSessionLevel()->CreateEntity( "Entity" );

	ClickableLevelEditor editor;
	editor.SelectEntity( entity );
	editor.OnViewportPicked( PickResult{}, Vec2( 10.0f, 20.0f ) );

	EXPECT_EQ( editor.GetSelectedEntity(), nullptr );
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

	LevelEditor                             editor;
	const std::vector<unique<Entity>>& entities = editor.GetLevel()->GetEntities();

	ASSERT_EQ( entities.size(), 2u );
	EXPECT_EQ( entities[0].get(), first );
	EXPECT_EQ( entities[1].get(), second );
}

TEST( InputCaptureTests, CapturedKeysAndButtonsReportAsUp )
{
	Input inputState;

	inputState.SetCaptured( true, true );

	EXPECT_TRUE( inputState.IsKeyUp( eInputKeys::W ) );
	EXPECT_FALSE( inputState.IsKeyDown( eInputKeys::W ) );
	EXPECT_TRUE( inputState.IsMouseButtonUp( eInputMouseButtons::RIGHT ) );
	EXPECT_FALSE( inputState.IsMouseButtonDown( eInputMouseButtons::RIGHT ) );
	EXPECT_FALSE( inputState.IsMouseMoving() );
}

TEST( EditorLevelTests, OpenLevelClearsTheSelection )
{
	ScopedTempDir directory;
	{
		Level saved;
		saved.CreateEntity( "Other" );
		ASSERT_TRUE( saved.SaveAs( directory.PathTo( "other.lvl" ) ) );
	}

	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;
	editor.SelectEntity( App::GetSession().GetCurrentLevel()->CreateEntity( "Selected" ) );

	EXPECT_TRUE( editor.OpenLevel( "other" ) );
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

	EXPECT_TRUE( editor.SaveLevelAs( "named" ) );
	EXPECT_TRUE( std::filesystem::exists( directory.PathTo( "levels/named.lvl" ) ) );

	App::GetSession().Shutdown();
}

TEST( EditorLevelTests, SaveLevelAsKeepsAnExistingExtension )
{
	ScopedTempDir directory;
	ASSERT_TRUE( App::GetSession().Init( "", "", directory.GetPath() ) );

	LevelEditor editor;

	EXPECT_TRUE( editor.SaveLevelAs( "named.lvl" ) );
	EXPECT_TRUE( std::filesystem::exists( directory.PathTo( "levels/named.lvl" ) ) );
	EXPECT_FALSE( std::filesystem::exists( directory.PathTo( "levels/named.lvl.lvl" ) ) );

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
