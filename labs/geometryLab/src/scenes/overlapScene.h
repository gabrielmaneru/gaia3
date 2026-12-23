#pragma once

#include "labScene.h"
#include "labShapes.h"

// Two shapes, red when they overlap. A plane or a frustum as the second tells which side the first is on
class OverlapScene : public LabScene
{
public:
	OverlapScene();

	const char* GetName() const override { return "Overlap"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool GetHandleShape( u32 handle, LabShape& outShape ) const override;

private:
	enum class Outcome : u8
	{
		Apart,
		Overlapping,
		Front,
		Behind,
		Crossing,
		Inside,
		Outside,
		NoTest
	};

	static const char*  GetOutcomeText( Outcome outcome );
	static const Color& GetOutcomeColor( Outcome outcome );

	// Note: A combo of the shapes the first, or the second, can be
	static void DrawShapeCombo( const char* label, LabShape& inOutShape, bool bSecond );

	u32      m_First       = 0;
	u32      m_Second      = 0;
	LabShape m_FirstShape  = LabShape::OrientedBox;
	LabShape m_SecondShape = LabShape::OrientedBox;
	Outcome  m_Outcome     = Outcome::NoTest;
};
