#pragma once

#include "labScene.h"
#include "labModels.h"
#include "labShapes.h"

#include <core/math/geometry/raycast.h>

// A ray and a target shape or mesh, with the hit point and its normal
class RaycastScene : public LabScene
{
public:
	RaycastScene();

	const char* GetName() const override { return "Raycast"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool GetHandleShape( u32 handle, LabShape& outShape ) const override;

private:
	enum class Target : u8
	{
		Plane,
		Sphere,
		AxisAlignedBox,
		OrientedBox,
		Capsule,
		Triangle,
		Mesh,
		Count
	};

	static const char* GetTargetName( Target target );

	u32      m_Ray    = 0;
	u32      m_Target = 0;
	Target   m_Kind   = Target::OrientedBox;
	LabModel m_Model  = LabModel::Teapot;

	// Note: The last update's results, for the window
	bool   m_bHit = false;
	RayHit m_Hit;
	u32    m_Triangle = 0;
};
