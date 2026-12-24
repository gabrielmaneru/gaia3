#pragma once

#include "labScene.h"
#include "labShapes.h"

// Two shapes, which are red when they overlap. When the second is a plane or a frustum, it shows the side that the first one is on
class OverlapScene : public LabScene
{
public:
	OverlapScene();

	const char* GetName() const override { return "Overlap"; }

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

	// Note: A list with the shapes that can be the first, or the second
	static void DrawShapeCombo( const char* label, LabShape& inOutShape, bool bSecond );

	u32      m_First       = 0;
	u32      m_Second      = 0;
	LabShape m_FirstShape  = LabShape::OrientedBox;
	LabShape m_SecondShape = LabShape::OrientedBox;
	Outcome  m_Outcome     = Outcome::NoTest;
};
