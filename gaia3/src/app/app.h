#pragma once

#include <app/editor/editorShell.h>
#include <app/scene/session.h>
#include <core/gfx/renderer/renderer.h>
#include <core/platform/window.h>

#include <functional>
#include <string>
#include <vector>

struct AppConfig
{
	rect        canvas = { 800, 600 };
	std::string title  = "";

	std::string startLevel = "";

	std::string appPath    = "";
	std::string commonPath = R"(..\..\gaia3\assets\)";

	// Note: More folders with assets, in order. When a name is repeated, they win over the common folder, and the app's own folder wins over
	// them. New files are only saved in the app's folder
	std::vector<std::string> extraPaths;

	EditorConfig editor;

	// Note: When it is empty, the app makes a LevelEditor
	std::function<unique<EditorShell>( const EditorConfig& )> createEditorFn;

	// Note: Physics steps per second, for any frame rate
	u32 physicsRate = PhysicsWorld::kDefaultStepRate;

	// Note: With 0 the app runs until its window closes
	u64 maxFrames = 0;
};

class App
{
public:
	static bool Init( const AppConfig& config );
	static void Run();
	static void Shutdown();

	static Window&   GetWindow() { return m_Window; }
	static Renderer& GetRenderer() { return m_Renderer; }
	static Session&  GetSession() { return m_Session; }

	// Note: Null without an editor
	static EditorShell* GetEditor() { return m_Editor.get(); }

private:
	// Note: Finds and loads the shaders that the renderer names
	static void LinkRenderer();

	static Window              m_Window;
	static Renderer            m_Renderer;
	static Session             m_Session;
	static unique<EditorShell> m_Editor;
	static u64                 m_MaxFrames;
};
