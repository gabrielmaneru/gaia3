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

	// Note: More folders to find assets in, in order. They win over the common ones and the app's win over them. Saving only
	// writes to the app's
	std::vector<std::string> extraPaths;

	EditorConfig editor;

	// Note: Empty builds the LevelEditor
	std::function<unique<EditorShell>( const EditorConfig& )> createEditorFn;

	// Note: Physics steps per second, whatever the frame rate
	u32 physicsRate = PhysicsWorld::kDefaultStepRate;

	// Note: Zero runs until the window closes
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
	// Note: Finds the shaders that the renderer names
	static void LinkRenderer();

	static Window              m_Window;
	static Renderer            m_Renderer;
	static Session             m_Session;
	static unique<EditorShell> m_Editor;
	static u64                 m_MaxFrames;
};
