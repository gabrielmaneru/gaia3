#pragma once

#include "labScene.h"

#include <app/editor/editorShell.h>
#include <core/system/types.h>

#include <functional>
#include <vector>

using LabSceneMakerFn = std::function<unique<LabScene>()>;

// The editor of the labs, which shows one setup of a scene at a time over the whole window. The Scenes window chooses it, the Scene window
// has its settings and results, and the Help menu has the keys
class LabEditor : public EditorShell
{
public:
	explicit LabEditor( const EditorConfig& config, const std::vector<LabSceneMakerFn>& sceneMakerFns );

	// Note: Opens a setup of the scene in a new level, with its own camera
	void OpenScene( u32 scene, u32 setup = 0 );

	// Note: Shows every setup of every scene for a few frames, without and with Details, and then closes the lab
	void OpenAll();

	// Note: Call it before the app shuts down, as the scene can hold parts of the level
	void CloseScene() { GetScene().Close(); }

protected:
	void DrawMenus() override;
	void DrawPanels() override;

	bool GetGizmoTarget( ScaledTransform& outTransform ) const override;
	void SetGizmoTarget( const ScaledTransform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

private:
	void UpdateKeys();

	// Note: The next or the last setup, also in another scene. Does nothing at the ends of the list
	void OpenNext();
	void OpenPrevious();

	bool IsLast() const;

	// Note: Follows OpenAll
	void UpdateOpenAll();

	// Note: The height that fits under the menu bar, in pixels
	float GetTallestWindow() const;

	// Note: One row of the list, with an arrow when it has several setups. The one that is shown has a reload icon. Returns true when it is clicked
	bool DrawSceneEntry( const char* name, bool bHasSetups, bool bOpen ) const;
	void DrawScenesWindow();
	void DrawSceneWindow();

	// Note: The checkboxes that every scene shares: Animate, Details and Wireframe
	void DrawSceneToggles();
	void DrawGizmoButtons();

	// Note: Draws a cross at each handle, and highlights the selected one
	void DrawHandles();

	// Note: Makes the current scene again, with its handles and settings as they were at the start
	void ReloadScene();

	void OpenLevel();

	LabScene& GetScene() const { return *m_Scenes[m_Current]; }

	std::vector<LabSceneMakerFn>  m_SceneMakerFns;
	std::vector<unique<LabScene>> m_Scenes;
	u32                           m_Current = 0;

	// Note: The frames that OpenAll has shown the setup for
	bool m_bOpeningAll = false;
	int  m_ShownFrames = 0;
};

// Note: The main function of a lab. -frames N closes it after N frames, for a test that checks that it starts. -scene N and
// -setup N open that setup of that scene first, counting from 0. -all shows every setup and then closes it
int RunLab( const char* title, const std::vector<LabSceneMakerFn>& sceneMakerFns, int argc, char** argv );
