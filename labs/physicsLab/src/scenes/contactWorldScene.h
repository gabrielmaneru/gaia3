#pragma once

#include "entityScene.h"

// Many bodies drifting around a mesh, with the pairs their world finds near and the contacts of those that touch
class ContactWorldScene : public EntityScene
{
public:
	const char* GetName() const override { return "Contacts in a world"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

private:
	void Build() override;

	// Note: The room has no walls, so the bodies turn around when they leave it
	void KeepInside();

	int  m_Count      = 60;
	bool m_bShowPairs = false;
};
