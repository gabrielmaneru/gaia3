#pragma once

#include "labScene.h"

#include <core/math/vector.h>

// The closest points between a shape and a point or a segment
class ClosestPointScene : public LabScene
{
public:
	ClosestPointScene();

	const char* GetName() const override { return "Closest points"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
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

	// Note: The results of the last update, for the window
	Vec3 m_OnQuery;
	Vec3 m_OnShape;
};
