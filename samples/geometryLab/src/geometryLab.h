#pragma once

#include "labScene.h"

#include <core/types.h>
#include <editor/editorShell.h>

#include <functional>
#include <vector>

// A floating editor over the whole window that shows the geometry library one scene at a time. The Scenes window
// picks the scene, the Scene window shows its settings and results, the Help window the keys
class GeometryLab : public EditorShell
{
public:
	explicit GeometryLab( const EditorConfig& config );

protected:
	void DrawPanels() override;

	bool GetGizmoTarget( Transform& outTransform ) const override;
	void SetGizmoTarget( const Transform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

private:
	void DrawScenesWindow();
	void DrawSceneWindow();
	void DrawHelpWindow();

	// Note: A cross at each handle, the selected one highlighted
	void DrawHandles();

	void SelectScene( u32 scene );

	// Note: Builds the current scene again, its handles and settings as they started
	void ReloadScene();

	LabScene& GetScene() const { return *m_Scenes[m_Current]; }

	std::vector<std::function<unique<LabScene>()>> m_SceneMakerFns;
	std::vector<unique<LabScene>>                  m_Scenes;
	u32                                            m_Current = 0;
};
