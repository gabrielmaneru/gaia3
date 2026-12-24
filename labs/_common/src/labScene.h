#pragma once

#include "labShapes.h"

#include <core/math/geometry/raycast.h>
#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/system/types.h>

#include <functional>
#include <string>
#include <vector>

// Note: Gives where a handle is, from the seconds since the start of its path
using LabPathFn = std::function<ScaledTransform( float time )>;

// Note: Something in a scene that the gizmo can move. A click on its shape, or near its position on the screen, selects it
struct LabHandle
{
	std::string     name;
	ScaledTransform transform;

	// Note: Empty for a handle that only the gizmo moves
	LabPathFn pathFn;

	// Note: For something that is only drawn in the details
	bool bOnlyInDetails = false;
};

// Note: How a scene with models shows its bodies
enum class LabLook : u8
{
	Models,
	Wireframe,
	WireframeOverModels
};

// Note: Where the camera starts, in degrees
struct LabView
{
	Vec3  target   = Vec3::V_Zero;
	float distance = 12.0f;
	float yaw      = 25.0f;
	float pitch    = -25.0f;
};

// Note: One of the things that a scene can show, with how it starts. The help is a tooltip, for what doesn't fit in one sentence
struct LabSetup
{
	const char* name        = "";
	const char* description = "";
	const char* help        = "";
	bool        bWireframe  = false;

	// Note: To see how the colliders fit their models. The models stay while the wireframe is on
	bool bKeepsModels = false;

	// Note: The sun only has shadows in an area this wide, around the middle of the scene. The smaller it is, the sharper they are
	float shadowSize = 40.0f;

	LabView view;
};

// A scene of a lab. It has the handles that can be moved, the tests that it runs on them, its settings and its drawing
class LabScene
{
public:
	static constexpr u32 kNoHandle = ~0u;

	virtual ~LabScene() = default;

	virtual const char* GetName() const = 0;

	// Note: Called when a setup of the scene is shown, in a new level that only has a camera and lights. Scenes with entities create them here
	virtual void Open() {}

	// Note: Called before its level is destroyed
	virtual void Close() {}

	// Note: True for a scene that can show models instead of the wireframe. Only then the editor has the Wireframe toggle
	virtual bool HasModels() const { return false; }

	// Note: Runs the tests of the scene and draws its shapes with debugDraw. Called every frame, after the level's update
	virtual void Update() = 0;

	// Note: Draws the settings and results of the scene in the Scene window
	virtual void DrawWindow() {}

	// Note: The lists, numbers and settings that explain how it works. They are only drawn while Details is on
	virtual bool HasDetails() const { return false; }
	virtual void DrawDetails() {}

	// Note: Shows the setup from its start, with the settings as they are
	virtual void StartAgain();

	// Note: Gives the shape that the handle moves, so a click on the shape selects it. Returns false for a handle without a shape
	virtual bool GetHandleShape( u32 handle, LabShape& outShape ) const { return false; }

	// Note: Override it for a handle that moves something that isn't a LabShape
	virtual bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const;

	// Note: Called for a click that didn't hit the shape of any handle
	virtual void OnClicked( const Ray& ray ) {}

	const std::vector<LabHandle>& GetHandles() const { return m_Handles; }
	LabHandle&                    GetHandle( u32 handle ) { return m_Handles[handle]; }
	bool                          IsHandleShown( u32 handle ) const { return m_bDetails || !m_Handles[handle].bOnlyInDetails; }

	u32  GetSelected() const { return m_Selected; }
	void SetSelected( u32 handle ) { m_Selected = handle; }

	const std::vector<LabSetup>& GetSetups() const { return m_Setups; }
	u32                          GetSetup() const { return m_Setup; }

	// Note: Also goes back to how the setup starts. Call it before Open
	void SetSetup( u32 setup );

	// Note: While it is animated, each handle with a path follows it. Turning it on starts the paths again
	bool HasPaths() const;
	bool IsAnimated() const { return m_bAnimated; }
	void SetAnimated( bool bAnimated );
	void MoveHandles( float deltaTime );

	// Note: Turning them on also stops the animation, to look at one moment
	bool ShowsDetails() const { return m_bDetails; }
	void SetShowsDetails( bool bDetails );

	// Note: When it is on, the scene shows the lines of the colliders
	bool    IsWireframe() const { return m_bWireframe; }
	void    SetWireframe( bool bWireframe ) { m_bWireframe = bWireframe; }
	LabLook GetLook() const;

	Matrix44 GetHandleMatrix( u32 handle ) const;

protected:
	// Note: Call it in the constructor. Every scene has at least one
	LabSetup& AddSetup( const char* name, const char* description );

	// Note: For the last setup that was added
	void SetHelp( const char* help ) { m_Setups.back().help = help; }

	u32  AddHandle( const std::string& name, const Vec3& position );
	void SetPath( u32 handle, const LabPathFn& pathFn );
	Vec3 GetHandlePosition( u32 handle ) const { return m_Handles[handle].transform.position; }

private:
	std::vector<LabSetup>  m_Setups;
	u32                    m_Setup = 0;
	std::vector<LabHandle> m_Handles;
	u32                    m_Selected   = kNoHandle;
	bool                   m_bWireframe = false;
	bool                   m_bDetails   = false;
	bool                   m_bAnimated  = true;
	float                  m_PathTime   = 0.0f;
};
