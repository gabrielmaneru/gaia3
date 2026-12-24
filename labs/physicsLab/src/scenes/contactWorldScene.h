#pragma once

#include "driftingScene.h"

#include <vector>

// Many bodies that move around a mesh, with the pairs that the world finds and the contacts of the ones that touch
class ContactWorldScene : public DriftingScene
{
public:
	ContactWorldScene();

	const char* GetName() const override { return "Contacts in a world"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

private:
	void Build() override;

	int  m_Count      = 60;
	bool m_bShowPairs = false;

	// Note: How long each entity stays orange, in seconds
	std::vector<float> m_MarkedTimes;
};
