#pragma once

#include "labScene.h"

#include <core/math/vector.h>

// A query point or segment and a shape, with the closest points between them
class ClosestPointScene : public LabScene
{
public:
	ClosestPointScene();

	const char* GetName() const override { return "Closest points"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool GetHandleShape( u32 handle, LabShape& outShape ) const override;

private:
	enum class Test : u8
	{
		Segment,
		Plane,
		Sphere,
		AxisAlignedBox,
		OrientedBox,
		Capsule,
		Triangle,
		SegmentAndSegment,
		SegmentAndTriangle,
		Count
	};

	static const char* GetTestName( Test test );
	static LabShape    GetTestShape( Test test );

	bool IsSegmentQuery() const { return m_Test == Test::SegmentAndSegment || m_Test == Test::SegmentAndTriangle; }

	u32  m_Query = 0;
	u32  m_Shape = 0;
	Test m_Test  = Test::Triangle;

	// Note: The last update's results, for the window
	Vec3 m_OnQuery;
	Vec3 m_OnShape;
};
