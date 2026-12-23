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

// The joints of the Collider tab, between the bodies of the model's collider. The selected one can be bent to see how far it
// goes, which never changes the model
class JointPanel
{
public:
	explicit JointPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	// Note: A new joint holds that body
	void Draw( u32 body );
	void DrawInViewport( const Matrix44& toWorld ) const;

	// Note: False when no joint is under the pixel
	bool Pick( const ScreenProjection& projection, Vec2 pixel, float reach );

	// Note: Null without one selected. An undo can take it away
	const ColliderJoint* GetSelected() const;
	void                 Select( std::optional<u32> joint );

	// Note: In the model's space, as part of a live edit
	void MoveSelected( const RigidTransform& place );

	// Note: How the bent joint moves a body, in the model's space
	RigidTransform GetBend( u32 body ) const;

	// Note: While a joint is bent, the bones of all the bodies with how each one is moved. Parents first
	std::vector<std::pair<u32, RigidTransform>> GetBentBones() const;

private:
	const ColliderData& GetData() const;
	std::string         GetBodyName( u32 body ) const;

	void AddJoint( u32 body );
	void DeleteSelected();

	// Note: As one undo step, or one for all the frames a slider is dragged for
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

	// Note: In the model's space, where the bent joint leaves it
	Vec3 GetBentPosition( const ColliderJoint& joint ) const;

	// Note: How the second body is turned around the joint's place
	Quat GetTurn( const ColliderJoint& joint ) const;

	EditableModel&     m_Model;
	std::optional<u32> m_Selected;

	// Note: The list scrolls to it once, after a click in the Viewport
	bool m_bRevealSelection = false;

	// Note: In radians, none at rest. A ball leans around X and Z from the middle of its cone and turns around Y, and a hinge
	// turns around X
	std::optional<Vec3> m_Bend;

	Inspector::ShownAngles m_ShownAngles;
	Inspector::ShownAngles m_ShownMiddle;
};
