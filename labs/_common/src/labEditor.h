#pragma once

#include "labScene.h"

#include <core/types.h>
#include <editor/editorShell.h>

#include <functional>
#include <vector>

using LabSceneMakerFn = std::function<unique<LabScene>()>;

// A floating editor over the whole window that shows a lab one scene at a time. The Scenes window
// picks the scene, the Scene window shows its settings and results, the Help menu the keys
class LabEditor : public EditorShell
{
public:
	explicit LabEditor( const EditorConfig& config, const std::vector<LabSceneMakerFn>& sceneMakerFns );

protected:
	void DrawMenus() override;
	void DrawPanels() override;

	bool GetGizmoTarget( ScaledTransform& outTransform ) const override;
	void SetGizmoTarget( const ScaledTransform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

private:
	void DrawScenesWindow();
	void DrawSceneWindow();

	// Note: A cross at each handle, the selected one highlighted
	void DrawHandles();

	void SelectScene( u32 scene );

	// Note: Builds the current scene again, its handles and settings as they started
	void ReloadScene();

	LabScene& GetScene() const { return *m_Scenes[m_Current]; }

	std::vector<LabSceneMakerFn>  m_SceneMakerFns;
	std::vector<unique<LabScene>> m_Scenes;
	u32                           m_Current = 0;
};

// Note: A lab's whole main. -frames closes it after that many, for a test that only checks it starts
int RunLab( const char* title, const std::vector<LabSceneMakerFn>& sceneMakerFns, int argc, char** argv );
