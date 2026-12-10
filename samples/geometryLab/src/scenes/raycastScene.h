#pragma once

#include "labScene.h"
#include "labShapes.h"

#include <gfx/model/modelData.h>
#include <math/geometry/raycast.h>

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

	// Note: The mesh target is a cylinder, its triangles moved by the target's handle each frame
	ModelData m_Mesh;

	u32    m_Ray    = 0;
	u32    m_Target = 0;
	Target m_Kind   = Target::OrientedBox;

	// Note: The last update's results, for the window
	bool   m_bHit     = false;
	RayHit m_Hit;
	u32    m_Triangle = 0;
};
