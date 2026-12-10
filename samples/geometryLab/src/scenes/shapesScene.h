#pragma once

#include "labScene.h"

// Every shape in a row, each moved, turned and scaled by its handle through Transformed
class ShapesScene : public LabScene
{
public:
	ShapesScene();

	const char* GetName() const override { return "Shapes"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool GetHandleShape( u32 handle, LabShape& outShape ) const override;
};
