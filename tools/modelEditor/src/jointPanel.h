#pragma once

#include <app/editor/inspector.h>
#include <core/math/matrix.h>
#include <core/math/rasterizer.h>
#include <core/math/rigidTransform.h>
#include <core/math/vector.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <optional>
#include <string>
#include <utility>
#include <vector>

class EditableModel;

// The joints of the Collider tab, between the bodies of the model's collider. The selected joint can be bent to test how far it goes, which
// never changes the model
class JointPanel
{
public:
	explicit JointPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	// Note: A new joint is added between that body and another one
	void Draw( u32 body );
	void DrawInViewport( const Matrix44& toWorld ) const;

	// Note: Returns false when there is no joint under the pixel
	bool Pick( const ScreenProjection& projection, Vec2 pixel, float reach );

	// Note: Null when no joint is selected, or when an undo removed it
	const ColliderJoint* GetSelected() const;
	void                 Select( std::optional<u32> joint );

	// Note: In the model's space. It is part of a live edit
	void MoveSelected( const RigidTransform& place );

	// Note: How the bent joint moves that body, in the model's space
	RigidTransform GetBend( u32 body ) const;

	// Note: While a joint is bent, the bones of all the bodies and how each one moves. Parents go first
	std::vector<std::pair<u32, RigidTransform>> GetBentBones() const;

private:
	const ColliderData& GetData() const;
	std::string         GetBodyName( u32 body ) const;

	void AddJoint( u32 body );
	void DeleteSelected();

	// Note: Makes one undo step. While a slider is dragged, all its changes are the same step
	void Apply( const char* label, const ColliderJoint& joint );
	void ApplyLive( const char* label, const ColliderJoint& joint );

	void DrawList();
	void DrawSelected();
	void DrawBodies();
	void DrawPlace();
	void DrawBallLimits();
	void DrawHingeLimits();
	void DrawSpringLimits();
	void DrawCommon();
	void DrawBend();

	// Note: Where the joint is while the selected one is bent, in the model's space
	Vec3 GetBentPosition( const ColliderJoint& joint ) const;

	// Note: The turn of the second body around the joint
	Quat GetTurn( const ColliderJoint& joint ) const;

	EditableModel&     m_Model;
	std::optional<u32> m_Selected;

	// Note: Set by a click in the Viewport, for the list to scroll to the selection once
	bool m_bRevealSelection = false;

	// Note: In radians, and empty at rest. A ball joint leans around X and Z from the middle of its cone and turns around Y. A hinge turns around
	// X
	std::optional<Vec3> m_Bend;

	Inspector::ShownAngles m_ShownAngles;
	Inspector::ShownAngles m_ShownMiddle;
};
