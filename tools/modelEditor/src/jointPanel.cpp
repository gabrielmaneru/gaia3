#include "jointPanel.h"

#include "bodyOperations.h"
#include "editableModel.h"
#include "panelWidgets.h"

#include <core/app.h>
#include <core/containers.h>
#include <editor/debugDraw.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/joints/joint.h>
#include <physics/physicsActor.h>
#include <physics/physicsWorld.h>

#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <math.h>

using namespace PanelWidgets;

namespace
{
const std::vector<const char*> kTypeNames = { "Ball", "Hinge", "Spring" };

constexpr float kMoveSpeed = 0.005f;

bool EditAngle( const char* label, float& radians, float lowest, float highest )
{
	float degrees = ToDegrees( radians );
	if( !Inspector::EditSlider( label, degrees, lowest, highest, "%.0f deg" ) )
		return false;

	radians = ToRadians( Clamp( degrees, lowest, highest ) );
	return true;
}

// Note: The end that isn't edited follows when they would cross
bool EditRange( float& lowest, float& highest )
{
	constexpr float kMost = 180.0f;
	if( EditAngle( "Lowest", lowest, -kMost, kMost ) )
	{
		lowest  = Max( lowest, -kPi );
		highest = Max( lowest, highest );
		return true;
	}
	if( EditAngle( "Highest", highest, -kMost, kMost ) )
	{
		highest = Min( highest, kPi );
		lowest  = Min( lowest, highest );
		return true;
	}
	return false;
}

// Note: How a ball is bent while the model is at rest
Vec3 GetBallAtRest( const ColliderJoint& joint )
{
	const Quat  rest  = joint.middle.Inverse();
	const Quat  twist = NormalizeSafe( Quat( 0.0f, rest.y, 0.0f, rest.w ) );
	const Quat  swing = rest * twist.Inverse();
	const Vec3  axis( swing.x, 0.0f, swing.z );
	const float length = axis.Length();
	const float angle  = 2.0f * atan2f( length, swing.w );
	const Vec3  lean   = length > 0.0f ? axis * Scalar( angle / length ) : Vec3::V_Zero;
	return Vec3( lean.x, 2.0f * atan2f( twist.y, twist.w ), lean.z );
}
} // namespace

const ColliderData& JointPanel::GetData() const
{
	return m_Model.GetAsset().collider;
}

std::string JointPanel::GetBodyName( u32 body ) const
{
	const std::string& label = GetData().bodies[body].Editor_label;
	return std::to_string( body ) + " " + ( label.empty() ? "Body" : label );
}

const ColliderJoint* JointPanel::GetSelected() const
{
	return m_Selected.has_value() && *m_Selected < GetData().joints.size() ? &GetData().joints[*m_Selected] : nullptr;
}

void JointPanel::Select( std::optional<u32> joint )
{
	m_Model.EndLiveEdit();
	m_Selected         = joint;
	m_bRevealSelection = true;
	m_Bend.reset();
}

void JointPanel::Apply( const char* label, const ColliderJoint& joint )
{
	m_Bend.reset();
	m_Model.ApplyToCollider( label, [this, &joint]( ColliderData& data ) {
		data.joints[*m_Selected] = joint;
		return true;
	} );
}

void JointPanel::ApplyLive( const char* label, const ColliderJoint& joint )
{
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveCollider( [this, &joint]( ColliderData& data ) { data.joints[*m_Selected] = joint; } );
}

void JointPanel::MoveSelected( const RigidTransform& place )
{
	// Note: A spring moves whole
	ColliderJoint joint = *GetSelected();
	joint.end += place.position - joint.place.position;
	joint.place = place;
	ApplyLive( "Move Joint", joint );
}

void JointPanel::AddJoint( u32 body )
{
	const u32           second = body > 0 ? body : 1;
	const ColliderJoint joint  = BodyOperations::MakeJointBetween( GetData(), m_Model.GetAsset(), 0, second );
	Select( static_cast<u32>( GetData().joints.size() ) );
	m_Model.ApplyToCollider( "Add Joint", [&joint]( ColliderData& data ) {
		data.joints.push_back( joint );
		return true;
	} );
}

void JointPanel::DeleteSelected()
{
	const u32 index = *m_Selected;
	Select( std::nullopt );
	m_Model.ApplyToCollider( "Delete Joint", [index]( ColliderData& data ) {
		data.joints.erase( data.joints.begin() + index );
		return true;
	} );
}

void JointPanel::Draw( u32 body )
{
	if( GetSelected() == nullptr )
	{
		m_Selected.reset();
		m_Bend.reset();
	}
	if( GetData().bodies.size() < 2 )
		return;

	ImGui::SeparatorText( "Joints" );
	DrawList();
	if( ToolButton( "Add joint", "Holds the selected body to the first one, at its bone or at its middle. Below it can be set to any other two" ) )
	{
		AddJoint( body );
	}
	if( ToolButton( "Joints from bones", "A ball from each body with a bone to the one of the nearest bone above it, unless they are already joined. Only to start from, set the limits of each one afterwards" ) )
	{
		m_Model.ApplyToCollider( "Add Joints From Bones", [this]( ColliderData& data ) { return BodyOperations::AddJointsFromBones( data, m_Model.GetAsset() ) > 0; } );
	}
	if( GetSelected() != nullptr )
	{
		DrawSelected();
	}
}

void JointPanel::DrawList()
{
	if( GetData().joints.empty() )
		return;

	BeginList( "##Joints" );
	for( u32 i = 0; i < GetData().joints.size(); ++i )
	{
		const ColliderJoint& joint     = GetData().joints[i];
		const bool           bSelected = m_Selected == i;
		const std::string    bodies    = GetBodyName( joint.first ) + " - " + GetBodyName( joint.second );
		const std::string    label     = std::to_string( i ) + "  " + kTypeNames[static_cast<u64>( joint.type )] + ": " + bodies + "##Joint" + std::to_string( i );
		if( ImGui::Selectable( label.c_str(), bSelected ) )
		{
			Select( bSelected ? std::optional<u32>() : std::optional<u32>( i ) );
		}
		ImGui::SetItemTooltip( "Selects it, to move it with the gizmo. The game knows the joint and its bodies by their numbers" );
		if( bSelected && m_bRevealSelection )
		{
			ImGui::SetScrollHereY();
			m_bRevealSelection = false;
		}
	}
	ImGui::EndChild();
}

void JointPanel::DrawSelected()
{
	ImGui::SeparatorText( "Selected joint" );
	DrawBodies();
	DrawPlace();
	switch( GetSelected()->type )
	{
	case JointType::Ball:
		DrawBallLimits();
		break;
	case JointType::Hinge:
		DrawHingeLimits();
		break;
	case JointType::Spring:
		DrawSpringLimits();
		break;
	}
	DrawCommon();
	DrawBend();
	if( ToolButton( "Delete joint", "Its bodies stay, and nothing holds them together anymore" ) )
	{
		DeleteSelected();
	}
}

void JointPanel::DrawBodies()
{
	ColliderJoint joint = *GetSelected();
	int           type  = static_cast<int>( joint.type );
	if( Inspector::EditOption( "Type", type, kTypeNames ) )
	{
		// Note: As each one starts in the engine
		joint.type           = static_cast<JointType>( type );
		joint.bBodiesCollide = joint.type == JointType::Spring;
		Apply( "Change Joint Type", joint );
	}
	ImGui::SetItemTooltip( "A ball leans any way inside a cone, like a shoulder. A hinge only turns around an axis, like a knee. A spring holds two points at a distance" );

	std::vector<std::string> names;
	for( u32 i = 0; i < GetData().bodies.size(); ++i )
	{
		names.push_back( GetBodyName( i ) );
	}
	std::vector<const char*> choices;
	for( const std::string& name : names )
	{
		choices.push_back( name.c_str() );
	}

	int  first    = static_cast<int>( joint.first );
	int  second   = static_cast<int>( joint.second );
	bool bChanged = Inspector::EditOption( "First", first, choices );
	ImGui::SetItemTooltip( "The one that the angles are measured from" );
	bChanged |= Inspector::EditOption( "Second", second, choices );
	ImGui::SetItemTooltip( "The one that turns when it is bent below" );
	if( bChanged && first != second )
	{
		joint.first  = static_cast<u32>( first );
		joint.second = static_cast<u32>( second );
		Apply( "Change Joint Bodies", joint );
	}
}

void JointPanel::DrawPlace()
{
	ColliderJoint joint = *GetSelected();
	if( joint.type == JointType::Spring )
	{
		bool bChanged = Inspector::EditVec3( "Start", joint.place.position, kMoveSpeed );
		bChanged |= Inspector::EditVec3( "End", joint.end, kMoveSpeed );
		if( bChanged )
		{
			ApplyLive( "Move Joint", joint );
		}
		return;
	}

	RigidTransform place    = joint.place;
	bool           bChanged = Inspector::EditVec3( "Position", place.position, kMoveSpeed );
	bChanged |= Inspector::EditRotation( "Rotation", place.rotation, m_ShownAngles );
	ImGui::SetItemTooltip( "A hinge turns around its X, the red axis of the gizmo. The Y of a ball, the green one, goes along the limb" );
	if( bChanged )
	{
		MoveSelected( place );
	}
}

void JointPanel::DrawBallLimits()
{
	ColliderJoint joint    = *GetSelected();
	bool          bChanged = EditAngle( "Cone", joint.cone, 0.0f, 180.0f );
	ImGui::SetItemTooltip( "How far the limb can lean from the middle of the cone. 180 for any way" );
	joint.cone = Min( joint.cone, kPi );
	bChanged |= Inspector::EditRotation( "Middle", joint.middle, m_ShownMiddle );
	ImGui::SetItemTooltip( "Turns the cone away from how the model is at rest, as an arm goes further to the front than to the back" );
	bChanged |= EditRange( joint.lowest, joint.highest );
	ImGui::SetItemTooltip( "How far it can turn around the limb, to each side" );
	if( bChanged )
	{
		ApplyLive( "Change Joint Limits", joint );
	}
}

void JointPanel::DrawHingeLimits()
{
	ColliderJoint joint    = *GetSelected();
	bool          bChanged = EditRange( joint.lowest, joint.highest );
	ImGui::SetItemTooltip( "How far it can turn each way, with 0 for how the model is at rest. A knee only goes one of them" );
	bChanged |= EditAngle( "Motor speed", joint.motorSpeed, -720.0f, 720.0f );
	ImGui::SetItemTooltip( "Per second. It turns by itself at that speed, with the torque below" );
	if( Inspector::EditFloat( "Motor torque", joint.motorTorque ) )
	{
		joint.motorTorque = Max( joint.motorTorque, 0.0f );
		bChanged          = true;
	}
	ImGui::SetItemTooltip( "The most it turns with, in newton meters. 0 for no motor" );
	if( bChanged )
	{
		ApplyLive( "Change Joint Limits", joint );
	}
}

void JointPanel::DrawSpringLimits()
{
	constexpr float kSpeed = 0.01f;

	ColliderJoint joint    = *GetSelected();
	bool          bChanged = Inspector::EditFloat( "Length", joint.length, kSpeed );
	ImGui::SetItemTooltip( "In meters, where it rests without any weight" );
	bChanged |= Inspector::EditSlider( "Frequency", joint.frequency, 0.0f, 10.0f, "%.1f swings/s" );
	ImGui::SetItemTooltip( "How stiff it is. With 0 it is a rope that only holds at its longest" );
	bChanged |= Inspector::EditSlider( "Damping", joint.damping, 0.0f, 2.0f );
	ImGui::SetItemTooltip( "0 swings forever, and 1 stops without swinging" );
	bChanged |= Inspector::EditFloat( "Shortest", joint.shortest, kSpeed );
	ImGui::SetItemTooltip( "In meters. It stops hard there" );

	bool bLongest = joint.longest < FLT_MAX;
	if( Inspector::EditBool( "Has a longest", bLongest ) )
	{
		joint.longest = bLongest ? Max( joint.length, joint.shortest ) : FLT_MAX;
		Apply( "Change Joint Limits", joint );
		return;
	}
	if( bLongest )
	{
		bChanged |= Inspector::EditFloat( "Longest", joint.longest, kSpeed );
		ImGui::SetItemTooltip( "In meters. It stops hard there" );
	}
	if( bChanged )
	{
		joint.length    = Max( joint.length, 0.0f );
		joint.frequency = Max( joint.frequency, 0.0f );
		joint.damping   = Max( joint.damping, 0.0f );
		joint.shortest  = Max( joint.shortest, 0.0f );
		joint.longest   = Max( joint.longest, joint.shortest );
		ApplyLive( "Change Joint Limits", joint );
	}
}

void JointPanel::DrawCommon()
{
	ColliderJoint joint = *GetSelected();
	if( joint.type != JointType::Spring )
	{
		if( Inspector::EditFloat( "Friction", joint.friction, 0.05f ) )
		{
			joint.friction = Max( joint.friction, 0.0f );
			ApplyLive( "Change Joint Friction", joint );
		}
		ImGui::SetItemTooltip( "The torque that holds it still, in newton meters. A ragdoll without any can keep trembling" );
	}
	if( Inspector::EditBool( "Bodies collide", joint.bBodiesCollide ) )
	{
		Apply( "Change Joint Collisions", joint );
	}
	ImGui::SetItemTooltip( "Whether its two bodies touch each other. They usually overlap where they are joined" );
}

void JointPanel::DrawBend()
{
	const ColliderJoint& joint = *GetSelected();
	if( joint.type == JointType::Spring )
		return;

	ImGui::SeparatorText( "Bend it" );
	if( joint.type == JointType::Hinge )
	{
		Vec3 bend = m_Bend.value_or( Vec3::V_Zero );
		if( EditAngle( "Angle", bend.x, ToDegrees( joint.lowest ), ToDegrees( joint.highest ) ) )
		{
			m_Bend = bend;
		}
	}
	else
	{
		const float cone     = ToDegrees( joint.cone );
		Vec3        bend     = m_Bend.value_or( GetBallAtRest( joint ) );
		bool        bChanged = EditAngle( "Lean X", bend.x, -cone, cone );
		bChanged |= EditAngle( "Lean Z", bend.z, -cone, cone );
		bChanged |= EditAngle( "Turn", bend.y, ToDegrees( joint.lowest ), ToDegrees( joint.highest ) );
		if( bChanged )
		{
			// Note: Both leans together stay in the cone
			const float lean = Vec2( bend.x, bend.z ).Length();
			const float kept = lean > joint.cone ? joint.cone / lean : 1.0f;
			m_Bend           = Vec3( bend.x * kept, bend.y, bend.z * kept );
		}
	}

	ImGui::BeginDisabled( !m_Bend.has_value() );
	if( ToolButton( "Back to rest", "Bending only shows how far it goes, with the bones of the bodies that hang from it. It never changes the model" ) )
	{
		m_Bend.reset();
	}
	ImGui::EndDisabled();
}

Quat JointPanel::GetTurn( const ColliderJoint& joint ) const
{
	if( !m_Bend.has_value() || joint.type == JointType::Spring )
		return Quat::V_Identity;
	if( joint.type == JointType::Hinge )
		return GetQuatFromRotationVector( Vec3( m_Bend->x, 0.0f, 0.0f ) );

	return joint.middle * GetQuatFromRotationVector( Vec3( m_Bend->x, 0.0f, m_Bend->z ) ) * GetQuatFromRotationVector( Vec3( 0.0f, m_Bend->y, 0.0f ) );
}

RigidTransform JointPanel::GetBend( u32 body ) const
{
	const ColliderJoint* joint = GetSelected();
	if( joint == nullptr || !m_Bend.has_value() || !Contains( BodyOperations::GetMovedBodies( GetData(), *m_Selected ), body ) )
		return RigidTransform::V_Identity;

	return joint->place * RigidTransform( Vec3::V_Zero, GetTurn( *joint ) ) * Inverse( joint->place );
}

Vec3 JointPanel::GetBentPosition( const ColliderJoint& joint ) const
{
	return TransformPoint( GetBend( joint.first ), joint.place.position );
}

std::vector<std::pair<u32, RigidTransform>> JointPanel::GetBentBones() const
{
	std::vector<std::pair<u32, RigidTransform>> bent;
	if( GetSelected() == nullptr || !m_Bend.has_value() )
		return bent;

	// Note: Also those that stay, as they could hang from a bone that doesn't
	const EditableModelAsset& asset = m_Model.GetAsset();
	for( u32 i = 0; i < GetData().bodies.size(); ++i )
	{
		const u32 bone = GetData().bodies[i].bone;
		if( bone < asset.GetBoneCount() )
		{
			bent.emplace_back( bone, GetBend( i ) );
		}
	}
	std::stable_sort( bent.begin(), bent.end(), [&asset]( const auto& a, const auto& b ) { return BodyOperations::GetDepth( asset, a.first ) < BodyOperations::GetDepth( asset, b.first ); } );
	return bent;
}

void JointPanel::DrawInViewport( const Matrix44& toWorld ) const
{
	constexpr float kPointRadius = 0.02f;
	for( u32 i = 0; i < GetData().joints.size(); ++i )
	{
		ColliderJoint joint = GetData().joints[i];
		if( GetSelected() == nullptr || i != *m_Selected )
		{
			debugDraw::DrawSphere( Sphere( TransformPoint( toWorld, GetBentPosition( joint ) ), kPointRadius ), Color::V_White, false );
			continue;
		}
		joint.Editor_Transform( toWorld );

		// Note: Two actors only to draw it with, each in the middle of the shapes of its body
		PhysicsWorld  world;
		PhysicsActor& first  = *world.CreateActor();
		PhysicsActor& second = *world.CreateActor();
		first.SetInterpolatedPose( RigidTransform( TransformPoint( toWorld, BodyOperations::GetMiddle( GetData().bodies[joint.first] ) ), Quat::V_Identity ) );
		second.SetInterpolatedPose( RigidTransform( TransformPoint( toWorld, BodyOperations::GetMiddle( GetData().bodies[joint.second] ) ), Quat::V_Identity ) );
		const unique<Joint> made = MakeJoint( joint, &first, 0, &second, 0, Inverse( first.GetPose() ) );
		second.SetInterpolatedPose( joint.place * RigidTransform( Vec3::V_Zero, GetTurn( joint ) ) * Inverse( joint.place ) * second.GetPose() );
		if( EditorShell* editor = App::GetEditor() )
		{
			DrawJoint( editor->GetDebugDraw(), *made );
		}
	}
}

bool JointPanel::Pick( const ScreenProjection& projection, Vec2 pixel, float reach )
{
	for( u32 i = 0; i < GetData().joints.size(); ++i )
	{
		Vec2 place;
		if( projection.Project( GetBentPosition( GetData().joints[i] ), place ) && ( place - pixel ).Length() < reach )
		{
			Select( i );
			return true;
		}
	}
	return false;
}
