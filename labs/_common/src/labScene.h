#pragma once

#include "labShapes.h"

#include <core/math/geometry/raycast.h>
#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// Note: Something in a scene the gizmo moves, picked by clicking its shape or near its position on screen
struct LabHandle
{
	std::string     name;
	ScaledTransform transform;
};

// One page of the lab: the handles it moves, the tests it runs on them, its window contents and its drawing
class LabScene
{
public:
	static constexpr u32 kNoHandle = ~0u;

	virtual ~LabScene() = default;

	virtual const char* GetName() const        = 0;
	virtual const char* GetDescription() const = 0;

	// Note: When it is shown, in a new level with only a camera and its lights. For a scene that fills it with entities
	virtual void Open() {}

	// Note: Before its level goes
	virtual void Close() {}

	// Note: True when it has models to show instead of the wireframe, so the editor has the toggle
	virtual bool HasModels() const { return false; }

	// Note: Runs the scene's tests and draws its shapes with debugDraw, every frame, once the level has updated
	virtual void Update() = 0;

	// Note: The scene's settings and results, inside the Scene window
	virtual void DrawWindow() {}

	// Note: The shape a handle moves, so a click on the shape picks it. False for a handle without one
	virtual bool GetHandleShape( u32 handle, LabShape& outShape ) const { return false; }

	// Note: For a handle that moves something else than a LabShape
	virtual bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const;

	// Note: A click that hit no handle's shape
	virtual void OnClicked( const Ray& ray ) {}

	const std::vector<LabHandle>& GetHandles() const { return m_Handles; }
	LabHandle&                    GetHandle( u32 handle ) { return m_Handles[handle]; }

	u32  GetSelected() const { return m_Selected; }
	void SetSelected( u32 handle ) { m_Selected = handle; }

	// Note: On shows the colliders' lines, off the models
	bool IsWireframe() const { return m_bWireframe; }
	void SetWireframe( bool bWireframe ) { m_bWireframe = bWireframe; }

	Matrix44 GetHandleMatrix( u32 handle ) const;

protected:
	u32  AddHandle( const std::string& name, const Vec3& position );
	Vec3 GetHandlePosition( u32 handle ) const { return m_Handles[handle].transform.position; }

private:
	std::vector<LabHandle> m_Handles;
	u32                    m_Selected   = kNoHandle;
	bool                   m_bWireframe = true;
};
