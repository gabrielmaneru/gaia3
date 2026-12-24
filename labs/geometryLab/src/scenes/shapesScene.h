#pragma once

#include "labScene.h"

// Each shape keeps its type when it is transformed, so it can only grow to hold the result. Inside, lit, is the shape as it is stretched, and
// around it what its Transformed function gives
class ShapesScene : public LabScene
{
public:
	ShapesScene();

	const char* GetName() const override { return "Shapes"; }

	void Update() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
	bool GetHandleShape( u32 handle, LabShape& outShape ) const override;
};
