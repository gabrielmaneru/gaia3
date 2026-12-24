#pragma once

#include "labScene.h"
#include "labModels.h"
#include "labShapes.h"

#include <core/math/geometry/raycast.h>

#include <deque>
#include <vector>

// A ray against a shape or a mesh, with the point that it hits and the normal there
class RaycastScene : public LabScene
{
public:
	RaycastScene();

	const char* GetName() const override { return "Raycast"; }

	void Close() override { m_ModelView.Forget(); }
	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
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

	// Note: Also turns it, so the ray meets more than one side of a solid, and always goes through a plane
	void SetTarget( Target target );

	// Note: Tests every triangle of the model
	void RaycastModel( const Ray& ray, const Matrix44& matrix );

	// Note: Keeps the last points that the ray hit, and draws them with their normals. It starts again when the target changes
	void UpdateTrail( const Matrix44& targetMatrix );

	u32      m_Ray    = 0;
	u32      m_Target = 0;
	Target   m_Kind   = Target::OrientedBox;
	LabModel m_Model  = LabModel::Teapot;

	// Note: The results of the last update, for the window
	bool   m_bHit = false;
	RayHit m_Hit;
	u32    m_Triangle = 0;

	LabModelView m_ModelView;

	// Note: The points of the model where it is. Only moved again when the model or the target changes, as there can be many
	std::vector<Vec3> m_Points;
	LabModel          m_PointsModel = LabModel::Count;
	Matrix44          m_PointsMatrix;

	std::deque<RayHit> m_Trail;
	Matrix44           m_TrailTarget;
};
