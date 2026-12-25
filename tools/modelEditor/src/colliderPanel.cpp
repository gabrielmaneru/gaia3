#include "colliderPanel.h"

#include "assetFolders.h"
#include "bodyOperations.h"
#include "editableModel.h"
#include "panelWidgets.h"

#include <app/app.h>
#include <app/editor/editorStyle.h>
#include <app/editor/inspector.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/physics/colliderAsset.h>
#include <core/system/log.h>
#include <core/system/resourceManager.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <cfloat>
#include <cstring>
#include <filesystem>
#include <utility>

using namespace EditorStyle;
using namespace PanelWidgets;

namespace
{
// Note: The name that ImGui uses for a shape that is dragged
constexpr const char* kShapePayload = "ColliderShape";

// Note: The types that a shape can have, in the order of the list
const std::vector<const char*>  kTypeNames = { "Hull", "Sphere", "Box", "Capsule", "Cylinder" };
const std::vector<ColliderType> kTypes     = { ColliderType::Hull, ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };

const std::vector<const char*> kSideNames = { "+X", "-X", "+Y", "-Y", "+Z", "-Z" };

// Note: Has the same size on the screen at any distance
void DrawCornerBox( const Vec3& corner, const Vec3& eye, const Color& color )
{
	constexpr float kShare = 0.004f;
	const Vec3      half( Scalar( corner.Distance( eye ) * kShare ) );
	BoundingBox     box;
	box.Add( corner - half );
	box.Add( corner + half );
	debugDraw::DrawBox( box, Matrix44(), color, false, true );
}

std::string JoinNames( const std::vector<std::string>& names )
{
	std::string joined;
	for( const std::string& name : names )
	{
		joined += ( joined.empty() ? "" : ", " ) + name;
	}
	return joined;
}

std::string GetShapeLabel( const ColliderShape& shape )
{
	if( shape.type != ColliderType::Hull )
		return kTypeNames[IndexOf( kTypes, shape.type )];

	return ( shape.Editor_settings.meshes.empty() ? "Whole model" : JoinNames( shape.Editor_settings.meshes ) ) + ( shape.Editor_settings.planes.empty() ? "" : ", cut" );
}

// Note: Shows nothing when the text is empty
void ShowWarning( const std::string& text )
{
	if( text.empty() )
		return;

	ImGui::PushTextWrapPos( 0.0f );
	ImGui::TextColored( kColorOrange, "%s", text.c_str() );
	ImGui::PopTextWrapPos();
}
} // namespace

const ColliderData& ColliderPanel::GetData() const
{
	return m_Model.GetSource().collider;
}

u32 ColliderPanel::GetBodyIndex() const
{
	return GetData().IsEmpty() ? 0 : Min( m_BodyIndex, static_cast<u32>( GetData().bodies.size() ) - 1 );
}

const ColliderBody* ColliderPanel::GetBody() const
{
	return GetData().IsEmpty() ? nullptr : &GetData().bodies[GetBodyIndex()];
}

u32 ColliderPanel::GetShapeIndex() const
{
	return GetBody() == nullptr ? 0 : Min( m_ShapeIndex, static_cast<u32>( GetBody()->shapes.size() ) - 1 );
}

const ColliderShape* ColliderPanel::GetShape() const
{
	return GetBody() == nullptr ? nullptr : &GetBody()->shapes[GetShapeIndex()];
}

bool ColliderPanel::HasHull() const
{
	return GetShape() != nullptr && GetShape()->type == ColliderType::Hull;
}

void ColliderPanel::SelectShape( u32 body, u32 shape )
{
	m_Model.EndLiveEdit();
	m_Joints.Select( std::nullopt );
	m_BodyIndex        = body;
	m_ShapeIndex       = shape;
	m_bRevealSelection = true;
	m_Corner.reset();
	m_CutPose.reset();
	m_Message.clear();
}

bool ColliderPanel::HasSelectedCorner() const
{
	return m_bShown && HasHull() && m_Joints.GetSelected() == nullptr && m_Corner.has_value() && ( m_Model.IsLiveEditing() || ColliderOperations::HasCorner( GetShape()->hull, *m_Corner ) );
}

bool ColliderPanel::Apply( const char* label, const ColliderShape& shape )
{
	m_Message.clear();
	return m_Model.ApplyToCollider( label, [this, &shape]( ColliderData& data ) {
		if( data.IsEmpty() )
		{
			data.bodies.emplace_back().shapes.emplace_back();
		}
		data.bodies[GetBodyIndex()].shapes[GetShapeIndex()] = shape;
		return true;
	} );
}

void ColliderPanel::ApplyLive( const char* label, const ColliderShape& shape )
{
	m_Message.clear();
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveCollider( [this, &shape]( ColliderData& data ) { data.bodies[GetBodyIndex()].shapes[GetShapeIndex()] = shape; } );
}

void ColliderPanel::ApplyBodyLive( const char* label, const ColliderBody& body )
{
	m_Message.clear();
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveCollider( [this, &body]( ColliderData& data ) { data.bodies[GetBodyIndex()] = body; } );
}

const std::vector<Vec3>& ColliderPanel::GetPoints( const ColliderSettings& settings )
{
	if( m_PointsRevision != m_Model.GetRevision() )
	{
		m_Points.clear();
		m_PointsRevision = m_Model.GetRevision();
	}
	for( const ShapePoints& known : m_Points )
	{
		if( known.meshes == settings.meshes && known.planes == settings.planes )
			return known.points;
	}
	return m_Points.emplace_back( ShapePoints{ settings.meshes, settings.planes, ColliderOperations::GetModelPoints( m_Model.GetSource(), settings.meshes, settings.planes ) } ).points;
}

void ColliderPanel::Generate( const std::vector<std::string>& meshes )
{
	ColliderShape shape          = GetShape() != nullptr ? *GetShape() : ColliderShape();
	shape.Editor_settings.meshes = meshes;
	shape.hull                   = ColliderOperations::Generate( GetPoints( shape.Editor_settings ), shape.Editor_settings );
	if( shape.hull.IsEmpty() )
	{
		m_Message = "What it is made from is flat or out of its cuts, so there is no solid around it";
		return;
	}
	Apply( "Generate Collider", shape );
}

void ColliderPanel::AddShape( const std::vector<std::string>& meshes, bool bNewBody )
{
	ColliderShape shape;
	shape.Editor_settings.meshes = meshes;
	shape.hull                   = ColliderOperations::Generate( GetPoints( shape.Editor_settings ), shape.Editor_settings );
	if( shape.hull.IsEmpty() )
	{
		m_Message = "What it would be made from is flat, so there is no solid around it";
		return;
	}

	// Note: A new body moves the bone of the first selected mesh
	ColliderBody body;
	for( const ModelSource::Mesh& mesh : m_Model.GetSource().meshes )
	{
		if( !meshes.empty() && mesh.name == meshes[0] )
		{
			BodyOperations::SetBone( body, m_Model.GetSource(), mesh.bone );
			body.Editor_label = mesh.name;
		}
	}

	const u32 bodyIndex  = bNewBody ? static_cast<u32>( GetData().bodies.size() ) : GetBodyIndex();
	const u32 shapeIndex = bNewBody ? 0 : static_cast<u32>( GetBody()->shapes.size() );
	SelectShape( bodyIndex, shapeIndex );
	m_Model.ApplyToCollider( bNewBody ? "Add Body" : "Add Collider Shape", [&]( ColliderData& data ) {
		if( bNewBody )
		{
			data.bodies.push_back( body );
		}
		data.bodies[bodyIndex].shapes.push_back( shape );
		return true;
	} );
}

void ColliderPanel::AddBodiesFromBones( const std::vector<u32>& bones )
{
	SelectShape( static_cast<u32>( GetData().bodies.size() ), 0 );
	if( !m_Model.ApplyToCollider( "Add Bodies From Bones", [&]( ColliderData& data ) { return BodyOperations::AddBodiesFromBones( data, m_Model.GetSource(), bones ) > 0; } ) )
	{
		m_Message = "The selected bones already have a body, or move nothing";
	}
}

void ColliderPanel::DeleteShape()
{
	const u32 body  = GetBodyIndex();
	const u32 shape = GetShapeIndex();
	SelectShape( body, shape );
	m_Model.ApplyToCollider( "Delete Collider Shape", [body, shape]( ColliderData& data ) {
		BodyOperations::DeleteShape( data, body, shape );
		return true;
	} );
}

void ColliderPanel::DeleteBody()
{
	const u32 body = GetBodyIndex();
	SelectShape( body, 0 );
	m_Model.ApplyToCollider( "Delete Body", [body]( ColliderData& data ) {
		BodyOperations::DeleteBody( data, body );
		return true;
	} );
}

void ColliderPanel::MoveBody( u32 to )
{
	const u32 from = GetBodyIndex();
	SelectShape( to, GetShapeIndex() );
	m_Model.ApplyToCollider( "Move Body", [from, to]( ColliderData& data ) {
		BodyOperations::MoveBody( data, from, to );
		return true;
	} );
}

void ColliderPanel::MoveShape( u32 body, u32 shape, u32 toBody )
{
	u32 moved = toBody;
	m_Model.ApplyToCollider( "Move Shape To Body", [&]( ColliderData& data ) {
		moved = BodyOperations::MoveShape( data, body, shape, toBody );
		return true;
	} );
	SelectShape( moved, static_cast<u32>( GetData().bodies[moved].shapes.size() ) - 1 );
}

void ColliderPanel::Uncut()
{
	ColliderShape shape = *GetShape();
	shape.Editor_settings.planes.clear();
	shape.hull = ColliderOperations::Generate( GetPoints( shape.Editor_settings ), shape.Editor_settings );
	if( !shape.hull.IsEmpty() )
	{
		Apply( "Uncut Collider Shape", shape );
	}
}

void ColliderPanel::StartCut()
{
	SelectShape( GetBodyIndex(), GetShapeIndex() );
	m_CutPose = RigidTransform( GetShape()->hull.GetBounds().GetCenter(), Quat::V_Identity );
}

Plane ColliderPanel::GetCutPlane() const
{
	return Plane::FromPointAndNormal( m_CutPose->position, m_CutPose->rotation.Rotate( Vec3::V_Up ) );
}

void ColliderPanel::Cut()
{
	ColliderShape behind;
	ColliderShape front;
	if( !ColliderOperations::CutInTwo( *GetShape(), m_Model.GetSource(), GetCutPlane(), behind, front ) )
	{
		m_Message = "There has to be some of the shape on both sides of the plane";
		return;
	}

	const u32 body  = GetBodyIndex();
	const u32 index = GetShapeIndex();
	SelectShape( body, index );
	m_Model.ApplyToCollider( "Cut Collider Shape", [body, index, &behind, &front]( ColliderData& data ) {
		std::vector<ColliderShape>& shapes = data.bodies[body].shapes;
		shapes[index]                      = behind;
		shapes.insert( shapes.begin() + index + 1, front );
		return true;
	} );
}

void ColliderPanel::Draw( const std::vector<std::string>& selectedMeshes, const std::vector<u32>& selectedBones )
{
	m_bShown = ImGui::Begin( kWindow );
	if( !m_bShown )
	{
		ImGui::End();
		return;
	}

	if( m_Model.IsEmpty() )
	{
		ImGui::TextDisabled( "No model" );
		ImGui::End();
		return;
	}

	// Note: After an undo or a change of shape, the hull may not have a corner there anymore
	if( m_Corner.has_value() && !HasSelectedCorner() )
	{
		m_Corner.reset();
	}

	if( !HasHull() )
	{
		m_CutPose.reset();
	}

	DrawOpen();
	DrawBodies( selectedMeshes, selectedBones );
	ShowWarning( m_Message );
	m_Joints.Draw( GetBodyIndex() );

	// Note: Only shows the fields of one thing, the joint or the shape
	if( m_Joints.GetSelected() == nullptr )
	{
		DrawBody();
		DrawType();
		if( HasHull() || GetShape() == nullptr )
		{
			DrawGenerate( selectedMeshes );
		}
		else
		{
			DrawSolid();
		}
	}

	// Note: Checked again, as the buttons above can change the shape
	if( m_Joints.GetSelected() == nullptr && HasHull() )
	{
		DrawSettings();
		DrawCorners();
		DrawCuts();
		DrawPlaneCut();
		DrawStatistics();
	}
	if( GetShape() != nullptr )
	{
		if( m_Joints.GetSelected() == nullptr )
		{
			DrawPhysics();
		}
		DrawExport();
	}
	ImGui::End();
}

void ColliderPanel::DrawBodies( const std::vector<std::string>& selectedMeshes, const std::vector<u32>& selectedBones )
{
	ImGui::SeparatorText( "Bodies" );
	if( !GetData().IsEmpty() )
	{
		BeginList( "##Bodies" );
		for( u32 body = 0; body < GetData().bodies.size(); ++body )
		{
			DrawBodyRow( body );
		}
		DrawBonesWithoutBody();
		ImGui::EndChild();
	}

	ImGui::BeginDisabled( GetBody() == nullptr );
	if( ToolButton( "Add shape", "One more in the selected body, around the meshes selected in Object mode, or around the whole model without any" ) )
	{
		AddShape( selectedMeshes, false );
	}
	ImGui::EndDisabled();
	ImGui::BeginDisabled( selectedMeshes.empty() );
	if( ToolButton( "Add body", "One more that moves on its own, like a door. Around the meshes selected in Object mode" ) )
	{
		AddShape( selectedMeshes, true );
	}
	ImGui::EndDisabled();
	ImGui::BeginDisabled( selectedBones.empty() );
	if( ToolButton( "Bodies from bones", "One for each bone selected in Object mode, with a capsule around the part of the model it moves most. The bones under it that have no body count as part of it" ) )
	{
		AddBodiesFromBones( selectedBones );
	}
	ImGui::EndDisabled();
}

void ColliderPanel::DrawBonesWithoutBody() const
{
	std::vector<u32> taken;
	for( const ColliderBody& body : GetData().bodies )
	{
		taken.push_back( body.bone );
	}

	const ModelSource& source = m_Model.GetSource();
	std::vector<u32>   bones;
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		if( source.bones[bone].bJoint && !Contains( taken, bone ) )
		{
			bones.push_back( bone );
		}
	}
	if( bones.empty() || GetData().IsEmpty() )
		return;

	const std::string label = "Bones without a body: " + std::to_string( bones.size() ) + "###BonesWithoutBody";
	const bool        bOpen = ImGui::TreeNode( label.c_str() );
	ShowTooltip( "They are only drawn, and go with the nearest bone above them that has one" );
	if( !bOpen )
		return;

	for( const u32 bone : bones )
	{
		ImGui::TextDisabled( "%s", source.skeleton.bones[bone].name.c_str() );
	}
	ImGui::TreePop();
}

void ColliderPanel::DrawBodyRow( u32 body )
{
	const ColliderBody& shown = GetData().bodies[body];
	const std::string   name  = shown.Editor_label.empty() ? "Body" : shown.Editor_label;
	const std::string   bone  = shown.Editor_boneLabel.empty() || shown.Editor_boneLabel == shown.Editor_label ? "" : "  (" + shown.Editor_boneLabel + ")";
	const std::string   label = std::to_string( body ) + "  " + name + bone + "###Body" + std::to_string( body );

	ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_DefaultOpen;
	if( body == GetBodyIndex() && m_Joints.GetSelected() == nullptr )
	{
		flags |= ImGuiTreeNodeFlags_Selected;
	}
	const bool bOpen = ImGui::TreeNodeEx( label.c_str(), flags );
	if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
	{
		SelectShape( body, 0 );
	}
	ImGui::SetItemTooltip( "It moves as one solid, with all its shapes. The game knows it by its number, and 0 is the main one, that the entity goes with. Drop a shape here to move it to this body" );
	DropShape( body );
	if( !bOpen )
		return;

	// Note: The count is read each time, as dropping a shape can remove one
	for( u32 shape = 0; body < GetData().bodies.size() && shape < GetData().bodies[body].shapes.size(); ++shape )
	{
		DrawShapeRow( body, shape );
	}
	ImGui::TreePop();
}

void ColliderPanel::DrawShapeRow( u32 body, u32 shape )
{
	const std::string name      = std::to_string( shape ) + "  " + GetShapeLabel( GetData().bodies[body].shapes[shape] );
	const std::string label     = name + "##Shape" + std::to_string( shape );
	const bool        bSelected = body == GetBodyIndex() && shape == GetShapeIndex() && m_Joints.GetSelected() == nullptr;

	ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth;
	if( bSelected )
	{
		flags |= ImGuiTreeNodeFlags_Selected;
	}
	ImGui::TreeNodeEx( label.c_str(), flags );
	if( ImGui::IsItemClicked() )
	{
		SelectShape( body, shape );
	}
	if( bSelected && m_bRevealSelection )
	{
		ImGui::SetScrollHereY();
		m_bRevealSelection = false;
	}
	ImGui::SetItemTooltip( "A click on it in the Viewport selects it too. Drag it to another body to move it there" );
	if( ImGui::BeginDragDropSource() )
	{
		const u32 dragged[] = { body, shape };
		ImGui::SetDragDropPayload( kShapePayload, dragged, sizeof( dragged ) );
		ImGui::TextUnformatted( name.c_str() );
		ImGui::EndDragDropSource();
	}
	DropShape( body );
}

void ColliderPanel::DropShape( u32 body )
{
	if( !ImGui::BeginDragDropTarget() )
		return;

	if( const ImGuiPayload* payload = ImGui::AcceptDragDropPayload( kShapePayload ) )
	{
		const u32* dragged = static_cast<const u32*>( payload->Data );
		if( dragged[0] != body )
		{
			MoveShape( dragged[0], dragged[1], body );
		}
	}
	ImGui::EndDragDropTarget();
}

void ColliderPanel::DrawBody()
{
	if( GetBody() == nullptr )
		return;

	ImGui::SeparatorText( "Selected body" );
	ColliderBody body = *GetBody();
	if( Inspector::EditString( "Label", body.Editor_label ) )
	{
		ApplyBodyLive( "Change Body Label", body );
	}
	ImGui::SetItemTooltip( "Only to find it here. The game knows it by its number" );
	DrawBoneField();

	const u32   index = GetBodyIndex();
	const u32   last  = static_cast<u32>( GetData().bodies.size() ) - 1;
	const float width = ( ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x ) * 0.5f;
	ImGui::BeginDisabled( index == 0 );
	if( ImGui::Button( "Move up", ImVec2( width, 0.0f ) ) )
	{
		MoveBody( index - 1 );
	}
	ImGui::EndDisabled();
	ImGui::SetItemTooltip( "Swaps its number with the body above. The joints follow them, but code that uses the numbers doesn't" );
	ImGui::SameLine();
	ImGui::BeginDisabled( index == last );
	if( ImGui::Button( "Move down", ImVec2( width, 0.0f ) ) )
	{
		MoveBody( index + 1 );
	}
	ImGui::EndDisabled();
	ImGui::SetItemTooltip( "Swaps its number with the body below. The joints follow them, but code that uses the numbers doesn't" );
	if( ToolButton( "Delete body", "With its shapes and its joints. The bodies after it get a number less" ) )
	{
		DeleteBody();
	}
}

void ColliderPanel::DrawBoneField()
{
	if( GetBody() == nullptr )
		return;

	const ModelSource& source = m_Model.GetSource();
	ColliderBody       body   = *GetBody();
	const std::string  shown  = body.bone < source.GetBoneCount() ? source.skeleton.bones[body.bone].name : "None";
	Inspector::PropertyLabel( "Bone" );
	if( ImGui::BeginCombo( "##Bone", shown.c_str(), ImGuiComboFlags_HeightLarge ) )
	{
		if( ImGui::Selectable( "None", body.bone == ColliderBody::kNoBone ) )
		{
			BodyOperations::SetBone( body, source, ColliderBody::kNoBone );
			ApplyBodyLive( "Change Body Bone", body );
		}
		for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
		{
			ImGui::PushID( static_cast<int>( bone ) );
			if( ImGui::Selectable( Inspector::GetBoneLabel( source.skeleton, bone ).c_str(), bone == body.bone ) )
			{
				BodyOperations::SetBone( body, source, bone );
				ApplyBodyLive( "Change Body Bone", body );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ImGui::SetItemTooltip( "What it moves of the model, with everything that hangs from it. Without one it still moves and collides, and nothing is drawn with it" );

	std::string                    warning;
	const std::vector<std::string> stray = BodyOperations::GetStrayMeshes( body, source );
	if( body.bone == ColliderBody::kNoBone && !body.Editor_boneLabel.empty() )
	{
		warning = "The model doesn't have its bone anymore, " + body.Editor_boneLabel;
	}
	else if( !stray.empty() )
	{
		warning = "These don't hang from its bone, so they would stay behind: " + JoinNames( stray );
	}
	ShowWarning( warning );
}

void ColliderPanel::DrawType()
{
	if( GetShape() == nullptr )
		return;

	ImGui::SeparatorText( "Selected shape" );
	int type = IndexOf( kTypes, GetShape()->type );
	if( Inspector::EditOption( "Type", type, kTypeNames ) )
	{
		ColliderShape shape = *GetShape();
		m_Corner.reset();
		if( ColliderOperations::SetType( shape, kTypes[type], m_Model.GetSource() ) )
		{
			Apply( "Change Shape Type", shape );
		}
		else
		{
			m_Message = "What it is made from is flat, so there is no solid around it";
		}
	}
	ImGui::SetItemTooltip( "The others cost less than a hull, and start with its size" );
	if( ToolButton( "Delete shape", "Takes it off its body, which goes too when it was the only one" ) )
	{
		DeleteShape();
	}
}

void ColliderPanel::DrawSolid()
{
	constexpr float kSpeed   = 0.005f;
	constexpr float kMinSize = 0.001f;
	if( GetShape() == nullptr )
		return;

	ColliderShape shape    = *GetShape();
	bool          bChanged = Inspector::EditVec3( "Position", shape.pose.position, kSpeed );
	bChanged |= Inspector::EditRotation( "Rotation", shape.pose.rotation, m_ShownAngles );
	if( shape.type == ColliderType::Box )
	{
		bChanged |= Inspector::EditVec3( "Size", shape.size, kSpeed );
	}
	else
	{
		bChanged |= Inspector::EditFloat( "Radius", shape.radius, kSpeed );
	}
	if( shape.type == ColliderType::Capsule || shape.type == ColliderType::Cylinder )
	{
		bChanged |= Inspector::EditFloat( "Height", shape.height, kSpeed );
		ImGui::SetItemTooltip( "All of it, also the round ends of a capsule" );
	}
	if( bChanged )
	{
		shape.size   = Max( shape.size, Vec3( kMinSize, kMinSize, kMinSize ) );
		shape.radius = Max( shape.radius, kMinSize );
		shape.height = Max( shape.height, kMinSize );
		ApplyLive( "Change Shape Size", shape );
	}
}

void ColliderPanel::DrawGenerate( const std::vector<std::string>& selectedMeshes )
{
	if( GetShape() == nullptr )
	{
		ShowWrappedNote( "A solid with few corners that physics uses instead of the model. It has no hollows, so one with them is cut in several shapes" );
	}
	else
	{
		const std::vector<std::string>& meshes = GetShape()->Editor_settings.meshes;
		ShowWrappedNote( "Made from " + ( meshes.empty() ? "the whole model" : JoinNames( meshes ) ) );
	}

	if( ToolButton( "Generate from the model", "Makes it again around every mesh, with the corners, fit and flat ends below. Only the pinned corners are kept as they are, and it stays on its side of where it was cut" ) )
	{
		Generate( {} );
	}
	ImGui::BeginDisabled( selectedMeshes.empty() );
	if( ToolButton( "Generate from the selected meshes", "The same around the meshes selected in Object mode, to leave out what shouldn't collide" ) )
	{
		Generate( selectedMeshes );
	}
	ImGui::EndDisabled();
}

void ColliderPanel::DrawSettings()
{
	ColliderShape shape      = *GetShape();
	int           maxCorners = static_cast<int>( shape.Editor_settings.maxCorners );
	Inspector::PropertyLabel( "Corners" );
	bool bChanged = ImGui::SliderInt( "##Corners", &maxCorners, ColliderOperations::kMinCorners, ColliderOperations::kMaxCorners, "%d", ImGuiSliderFlags_AlwaysClamp );
	ImGui::SetItemTooltip( "How many it can have. More are closer to the model, and slower to collide with. Pinned ones are kept, and flat ends add a few more" );

	bChanged |= Inspector::EditSlider( "Fit", shape.Editor_settings.fit, 0.0f, 1.0f );
	ImGui::SetItemTooltip( "0 is inside the model, so things sink into it a little. 1 is around all of it, so they leave a gap" );
	if( !bChanged )
		return;

	shape.Editor_settings.maxCorners = static_cast<u32>( maxCorners );
	shape.hull                       = ColliderOperations::Generate( GetPoints(), shape.Editor_settings );
	if( !shape.hull.IsEmpty() )
	{
		ApplyLive( "Change Collider Shape", shape );
	}
}

void ColliderPanel::DrawCorners()
{
	ImGui::SeparatorText( "Corners" );
	if( ToolButton( "Add where it sticks out most", "Adds the point of its part of the model farthest out of the collider, the red one in the Viewport. Press it again for more detail" ) )
	{
		ColliderShape shape = *GetShape();
		const Vec3    point = FindFarthestPoint().point;
		if( ColliderOperations::AddCorner( shape, point ) )
		{
			Apply( "Add Collider Corner", shape );
			m_Corner = point;
		}
		else
		{
			m_Message = shape.hull.GetMesh().GetCornerCount() >= ColliderOperations::kMaxCorners ? "It already has as many corners as it can" : "All it is made from is already inside";
		}
	}

	ImGui::Checkbox( "Add with a click", &m_bAddOnClick );
	ImGui::SetItemTooltip( "A click on a part of the model that sticks out, or on the red point, adds a corner there" );

	const u64 pinnedCount = GetShape()->Editor_settings.pinned.size();
	if( pinnedCount > 0 && ToolButton( "Unpin all", "Lets go of every pinned corner, the orange ones, so the shape is made only from the model again" ) )
	{
		ColliderShape shape = *GetShape();
		shape.Editor_settings.pinned.clear();
		Apply( "Unpin Collider Corners", shape );
	}

	if( !HasSelectedCorner() )
	{
		ShowWrappedNote( "Click a corner in the Viewport to move it with the gizmo" );
		return;
	}

	Vec3       position = *m_Corner;
	const Vec3 corner   = position;
	if( Inspector::EditVec3( "Position", position, 0.005f ) )
	{
		if( !m_Model.IsLiveEditing() )
		{
			m_DragStart  = *GetShape();
			m_DragCorner = corner;
		}
		ColliderShape shape = m_DragStart;
		if( ColliderOperations::MoveCorner( shape, m_DragCorner, position ) )
		{
			ApplyLive( "Move Collider Corner", shape );
			m_Corner = position;
		}
	}

	bool bPinned = ColliderOperations::IsPinned( *GetShape(), *m_Corner );
	if( ImGui::Checkbox( "Pinned", &bPinned ) )
	{
		ColliderShape shape = *GetShape();
		ColliderOperations::SetPinned( shape, *m_Corner, bPinned );
		Apply( bPinned ? "Pin Collider Corner" : "Unpin Collider Corner", shape );
	}
	ImGui::SetItemTooltip( "Stays when the shape or the cuts change. Added and moved corners are pinned" );
	if( ToolButton( "Delete corner", "Takes it off, so the collider is flatter there. Changing the shape can bring it back (Delete)" ) )
	{
		DeleteSelectedCorner();
	}
}

void ColliderPanel::DrawCuts()
{
	ImGui::SeparatorText( "Flat ends" );
	ColliderShape shape    = *GetShape();
	bool          bChanged = false;
	int           removed  = -1;
	for( u32 i = 0; i < shape.Editor_settings.cuts.size(); ++i )
	{
		ImGui::PushID( static_cast<int>( i ) );
		ColliderCut& cut  = shape.Editor_settings.cuts[i];
		int          side = static_cast<int>( cut.side );
		bChanged |= Inspector::EditOption( "Side", side, kSideNames );
		ImGui::SetItemTooltip( "-Y is the bottom" );
		cut.side = static_cast<u32>( side );

		float percent = cut.depth * 100.0f;
		bChanged |= Inspector::EditSlider( "Depth", percent, 0.0f, 50.0f, "%.1f %%" );
		ImGui::SetItemTooltip( "How far in from that side, as a share of the collider's size" );
		cut.depth = percent / 100.0f;
		if( ToolButton( "Remove", "Brings back what it cuts off" ) )
		{
			removed = static_cast<int>( i );
		}
		ImGui::PopID();
	}

	const bool bAdded = ToolButton( "Add flat end", "Cuts the collider flat on one side, like the bottom of something that has to stand" );
	if( bAdded )
	{
		shape.Editor_settings.cuts.push_back( ColliderCut{ 3, 0.02f } );
	}
	if( removed >= 0 )
	{
		shape.Editor_settings.cuts.erase( shape.Editor_settings.cuts.begin() + removed );
	}
	if( !bChanged && !bAdded && removed < 0 )
		return;

	shape.hull = ColliderOperations::Generate( GetPoints(), shape.Editor_settings );
	if( shape.hull.IsEmpty() )
		return;

	if( bChanged )
	{
		ApplyLive( "Change Flat End", shape );
	}
	else
	{
		Apply( bAdded ? "Add Flat End" : "Remove Flat End", shape );
	}
}

void ColliderPanel::DrawPlaneCut()
{
	ImGui::SeparatorText( "Cut in two" );
	if( !m_CutPose.has_value() )
	{
		if( ToolButton( "Cut with a plane", "Shows a plane to move and turn with the gizmo, where the shape will be cut" ) )
		{
			StartCut();
		}
		if( GetShape() != nullptr && !GetShape()->Editor_settings.planes.empty() && ToolButton( "Forget its cuts", "Makes the shape again from all of what it is made from. The other shapes stay as they are" ) )
		{
			Uncut();
		}
		return;
	}

	// Note: The angles that turn the plane, which faces up, toward each axis
	const std::pair<const char*, Vec3> kAxes[] = { { "Across X", Vec3( 0.0f, 0.0f, -90.0f ) }, { "Across Y", Vec3::V_Zero }, { "Across Z", Vec3( 90.0f, 0.0f, 0.0f ) } };
	const float                        width   = ( ImGui::GetContentRegionAvail().x - 2.0f * ImGui::GetStyle().ItemSpacing.x ) / 3.0f;
	for( const auto& [label, degrees] : kAxes )
	{
		if( ImGui::Button( label, ImVec2( width, 0.0f ) ) )
		{
			m_CutPose->rotation = GetQuatFromEuler( degrees );
		}
		ImGui::SetItemTooltip( "Turns the plane straight, with a half on each side of that axis" );
		ImGui::SameLine();
	}
	ImGui::NewLine();
	ShowWrappedNote( "Move the plane with W and turn it with E" );

	if( ToolButton( "Cut", "Makes a shape from the model on each side, with the same corners and fit" ) )
	{
		Cut();
	}
	if( ToolButton( "Cancel", "Puts the plane away" ) )
	{
		m_CutPose.reset();
	}
}

void ColliderPanel::DrawPhysics()
{
	ImGui::SeparatorText( "Physics" );
	ColliderShape shape = *GetShape();
	if( Inspector::EditFloat( "Density", shape.density, 0.01f ) )
	{
		shape.density = Max( shape.density, 0.0f );
		ApplyLive( "Change Shape Density", shape );
	}
	ImGui::SetItemTooltip( "How heavy it is for its size next to the other shapes. 0 for one that is only there to be touched" );

	bool bOwnFlags = shape.flags.has_value();
	if( ImGui::Checkbox( "Its own flags", &bOwnFlags ) )
	{
		shape.flags = bOwnFlags ? std::optional<CollisionFlags>( CollisionFlags() ) : std::nullopt;
		Apply( "Change Shape Flags", shape );
	}
	ImGui::SetItemTooltip( "What this shape touches. Without them it takes the ones of the PhysicsComponent" );
	if( shape.flags.has_value() && Inspector::EditCollisionFlags( *shape.flags ) )
	{
		Apply( "Change Shape Flags", shape );
	}
}

void ColliderPanel::DrawStatistics()
{
	ImGui::SeparatorText( "Result" );
	const ConvexHull&   hull = GetShape()->hull;
	const HalfEdgeMesh& mesh = hull.GetMesh();
	ImGui::Text( "%u corners, %u faces, %u edges", mesh.GetCornerCount(), mesh.GetFaceCount(), mesh.GetEdgeCount() );
	ImGui::Text( "Volume %.4g m3", hull.GetVolume() );

	BoundingBox bounds;
	float       volume    = 0.0f;
	float       farthest  = 0.0f;
	u32         hullCount = 0;
	for( const ColliderShape* shape : GetData().GetShapes() )
	{
		if( shape->type != ColliderType::Hull )
			continue;

		++hullCount;
		bounds.Add( shape->hull.GetBounds() );
		volume += shape->hull.GetVolume();
		farthest = Max( farthest, ColliderOperations::FindFarthestPoint( GetData(), GetPoints( shape->Editor_settings ) ).distance );
	}
	if( hullCount > 1 )
	{
		ImGui::Text( "Volume %.4g m3 with all its hulls", volume );
		ImGui::SetItemTooltip( "Where two shapes overlap counts twice" );
	}

	const Vec3 size = bounds.GetSize();
	ImGui::Text( "The model sticks out %.2f %%", 100.0f * farthest / Max( Max( size.x, size.y ), size.z ) );
	ImGui::SetItemTooltip( "Of all the shapes together, %.4g m. It is a share of the collider's largest side", farthest );
}

void ColliderPanel::DrawOpen()
{
	ImGui::SetNextItemWidth( -FLT_MIN );
	const bool bOpen = ImGui::BeginCombo( "##Open", "Open .collider", ImGuiComboFlags_HeightLarge );
	if( !bOpen )
	{
		ImGui::SetItemTooltip( "Puts an exported collider on this model, in place of the one it has. Undo brings that one back" );
		return;
	}

	// Note: The files of every folder, even the ones that another folder replaces. The project's go first
	const ResourceManager&          manager = App::GetSession().GetResourceManager();
	const std::vector<std::string>& folders = manager.GetFolders();
	bool                            bAny    = false;
	for( auto folder = folders.rbegin(); folder != folders.rend(); ++folder )
	{
		const std::vector<ResourceFile> files = manager.Editor_GetFiles<ColliderAsset>( *folder );
		if( files.empty() )
			continue;

		bAny = true;
		ImGui::SeparatorText( AssetFolders::GetName( *folder ).c_str() );
		for( const ResourceFile& file : files )
		{
			ImGui::PushID( file.path.c_str() );
			if( ImGui::Selectable( file.name.c_str() ) )
			{
				if( !Open( file ) )
				{
					m_Message = "It isn't a valid collider, the log says why";
				}
			}
			ImGui::SetItemTooltip( "%s", file.path.c_str() );
			ImGui::PopID();
		}
	}
	if( !bAny )
	{
		ImGui::TextDisabled( "No folder has any" );
	}
	ImGui::EndCombo();
}

bool ColliderPanel::Open( const ResourceFile& file )
{
	ColliderData opened;
	if( !ColliderAsset::ReadFile( file.path, opened ) )
	{
		GAIA_ERROR( "Model Editor: {} isn't a valid collider", file.path );
		return false;
	}

	const std::vector<std::string> missing = BodyOperations::FindBones( opened, m_Model.GetSource() );
	SelectShape( 0, 0 );
	m_Model.ApplyToCollider( "Open Collider", [&opened]( ColliderData& data ) {
		data = opened;
		return true;
	} );
	m_Message = missing.empty() ? "" : "The model doesn't have some of its bones: " + JoinNames( missing );
	SetExport( file.name, file.folder );
	return true;
}

// Note: Remembers where the collider was exported, until another model is opened
void ColliderPanel::SetExport( std::string_view name, const std::string& folder )
{
	m_ExportModel       = m_Model.GetName();
	m_ExportModelFolder = m_Model.GetFolder();
	m_ExportFolder      = folder;
	std::strncpy( m_ExportName, std::string( name ).c_str(), sizeof( m_ExportName ) - 1 );
}

void ColliderPanel::DrawExport()
{
	ImGui::SeparatorText( "Use it" );
	if( m_ExportModel != m_Model.GetName() || m_ExportModelFolder != m_Model.GetFolder() )
	{
		SetExport( m_Model.GetName(), m_Model.GetFolder() );
	}

	AssetFolders::DrawPicker( m_ExportFolder );
	Inspector::PropertyLabel( "Name" );
	ImGui::InputText( "##Name", m_ExportName, sizeof( m_ExportName ) );
	ImGui::SetItemTooltip( "The name a PhysicsComponent with the shape Compound finds it by. Importing a model brings the collider with its name from the same folder" );
	ImGui::BeginDisabled( m_ExportName[0] == '\0' );
	if( ToolButton( "Export .collider", "Writes it next to the model, or over the one with that name" ) )
	{
		m_Message = Export( m_ExportName, m_ExportFolder ) ? "" : "It couldn't be exported, the log says why";
	}
	ImGui::EndDisabled();

	if( ToolButton( "Remove collider", "Takes it off the model, with all its bodies and joints. The exported file stays" ) )
	{
		m_Model.ApplyToCollider( "Remove Collider", []( ColliderData& data ) {
			data = ColliderData();
			return true;
		} );
	}
}

bool ColliderPanel::Export( std::string_view name, const std::string& folder )
{
	if( folder.empty() || GetShape() == nullptr )
	{
		GAIA_ERROR( "Model Editor: there is no folder or no collider to export {}", name );
		return false;
	}

	const std::string           file = std::filesystem::path( name ).replace_extension( ".collider" ).string();
	const std::filesystem::path path = AssetFolders::GetSavePath<ColliderAsset>( App::GetSession().GetResourceManager(), file, folder, m_Model.GetPath() );
	if( !ColliderAsset::Editor_WriteFile( path.string(), m_Model.GetSource().collider ) )
	{
		GAIA_ERROR( "Model Editor: failed to write {}", path.string() );
		return false;
	}

	App::GetSession().GetResourceManager().Editor_AddFile( path.string() );
	GAIA_INFO( "Model Editor: exported {}", path.string() );
	return true;
}

void ColliderPanel::DrawHull( const ConvexHull& hull, const Vec3& eye, float shapeAlpha, bool bSelected ) const
{
	constexpr float kFaceAlpha = 0.18f;
	constexpr float kBackAlpha = 0.25f;

	// Note: Only fills the faces that look at the camera, and the edges behind them are fainter
	const HalfEdgeMesh& mesh = hull.GetMesh();
	std::vector<bool>   bFront;
	for( u32 face = 0; face < mesh.GetFaceCount(); ++face )
	{
		bFront.push_back( hull.GetPlanes()[face].GetSignedDistance( eye ) > 0.0f );
		const std::vector<Vec3> points = mesh.GetFacePoints( face );
		for( u64 i = 1; bSelected && bFront[face] && i + 1 < points.size(); ++i )
		{
			debugDraw::DrawTriangle( points[0], points[i], points[i + 1], Color::V_Teal.WithAlpha( kFaceAlpha ), false );
		}
	}
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		const HalfEdgeMesh::HalfEdge& halfEdge = mesh.GetHalfEdge( i );
		if( i < halfEdge.twin )
		{
			const bool  bSeen = bFront[halfEdge.face] || bFront[mesh.GetHalfEdge( halfEdge.twin ).face];
			const float alpha = ( bSeen ? 1.0f : kBackAlpha ) * shapeAlpha;
			debugDraw::DrawLine( mesh.GetCorner( halfEdge.corner ), mesh.GetCorner( mesh.GetEndCorner( i ) ), Color::V_Teal.WithAlpha( alpha ), false );
		}
	}
}

void ColliderPanel::DrawCutPlane( const Matrix44& toWorld ) const
{
	constexpr float kSize = 0.8f;

	// Note: Draws a square as large as the shape, and the outline of the cut
	const Plane      plane  = GetCutPlane();
	const ConvexHull hull   = GetShape()->hull.Transformed( toWorld );
	const Plane      placed = plane.Transformed( toWorld );
	const ConvexHull behind = ColliderOperations::Cut( hull, placed );
	debugDraw::DrawPlane( placed, TransformPoint( toWorld, m_CutPose->position ), hull.GetBounds().GetSize().Length() * kSize, Color::V_Orange, false );
	for( u32 face = 0; face < behind.GetMesh().GetFaceCount(); ++face )
	{
		constexpr float         kSameNormal = 0.9999f;
		const std::vector<Vec3> points      = behind.GetMesh().GetFacePoints( face );
		if( behind.GetPlanes()[face].normal.Dot( placed.normal ) < kSameNormal )
			continue;

		for( u64 i = 0; i < points.size(); ++i )
		{
			debugDraw::DrawLine( points[i], points[( i + 1 ) % points.size()], Color::V_White, false );
		}
	}
}

void ColliderPanel::DrawInViewport( const Matrix44& toWorld, const Vec3& eye )
{
	constexpr float kSameBodyAlpha  = 0.6f;
	constexpr float kOtherBodyAlpha = 0.3f;

	if( !m_bShown || GetShape() == nullptr )
		return;

	const bool bJoint = m_Joints.GetSelected() != nullptr;
	for( u32 body = 0; body < GetData().bodies.size(); ++body )
	{
		const RigidTransform bend        = m_Joints.GetBend( body );
		const Matrix44       bodyToWorld = toWorld * MakeTranslation( bend.position ) * MakeRotation( bend.rotation );
		for( u32 i = 0; i < GetData().bodies[body].shapes.size(); ++i )
		{
			const bool  bSelected  = !bJoint && body == GetBodyIndex() && i == GetShapeIndex();
			const float otherAlpha = bJoint || body == GetBodyIndex() ? kSameBodyAlpha : kOtherBodyAlpha;
			const float alpha      = bSelected ? 1.0f : otherAlpha;

			ColliderShape shape = GetData().bodies[body].shapes[i];
			shape.Transform( bodyToWorld );
			if( shape.type == ColliderType::Hull )
			{
				DrawHull( shape.hull, eye, alpha, bSelected );
				continue;
			}
			RigidTransform         pose;
			const unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
			collider->Editor_DebugDraw( pose, Color::V_Teal.WithAlpha( alpha ), false );
		}
	}

	m_Joints.DrawInViewport( toWorld );
	if( bJoint || !HasHull() )
		return;

	if( m_CutPose.has_value() )
	{
		DrawCutPlane( toWorld );
		return;
	}
	DrawHullCorners( toWorld, eye );
}

void ColliderPanel::DrawHullCorners( const Matrix44& toWorld, const Vec3& eye )
{
	constexpr float kBackAlpha = 0.25f;

	const ColliderShape& shape = *GetShape();
	const ConvexHull     hull  = shape.hull.Transformed( toWorld );
	const HalfEdgeMesh&  mesh  = hull.GetMesh();
	for( u32 i = 0; i < mesh.GetCornerCount(); ++i )
	{
		bool bSeen = false;
		mesh.VisitCorner( i, [&]( u32 halfEdge ) { bSeen |= hull.GetPlanes()[mesh.GetHalfEdge( halfEdge ).face].GetSignedDistance( eye ) > 0.0f; } );

		const Vec3& corner    = shape.hull.GetCorners()[i];
		const bool  bSelected = m_Corner.has_value() && corner == *m_Corner;
		Color       color     = ColliderOperations::IsPinned( shape, corner ) ? Color::V_Orange : Color::V_Teal;
		if( bSelected )
		{
			color = Color::V_White;
		}
		DrawCornerBox( mesh.GetCorner( i ), eye, color.WithAlpha( bSeen || bSelected ? 1.0f : kBackAlpha ) );
	}

	const ColliderOperations::FarthestPoint farthest = FindFarthestPoint();
	if( farthest.distance > 0.0f )
	{
		DrawCornerBox( TransformPoint( toWorld, farthest.point ), eye, Color::V_Red );
	}
}

std::vector<std::pair<u32, RigidTransform>> ColliderPanel::GetBentBones() const
{
	return m_bShown ? m_Joints.GetBentBones() : std::vector<std::pair<u32, RigidTransform>>();
}

bool ColliderPanel::Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface )
{
	if( !m_bShown || GetShape() == nullptr || m_CutPose.has_value() )
		return false;
	if( m_Joints.Pick( projection, pixel, reach ) )
		return true;
	if( m_Joints.GetSelected() != nullptr || !HasHull() )
		return PickShape( projection, pixel );

	// Note: Picks the corner under the mouse that is nearest to the camera
	std::optional<Vec3> picked;
	float               nearest = 0.0f;
	for( const Vec3& corner : GetShape()->hull.GetCorners() )
	{
		Vec2  place;
		float depth = 0.0f;
		if( projection.Project( corner, place, depth ) && ( place - pixel ).Length() < reach && ( !picked.has_value() || depth < nearest ) )
		{
			picked  = corner;
			nearest = depth;
		}
	}
	m_Corner = picked;
	if( picked.has_value() )
		return true;

	if( !m_bAddOnClick )
		return PickShape( projection, pixel );

	// Note: The red point can be clicked through the model, as it is also drawn over it
	ColliderShape                           shape    = *GetShape();
	const ColliderOperations::FarthestPoint farthest = FindFarthestPoint();
	Vec2                                    place;
	std::optional<Vec3>                     point = surface;
	if( farthest.distance > 0.0f && projection.Project( farthest.point, place ) && ( place - pixel ).Length() < reach )
	{
		point = farthest.point;
	}
	if( !point.has_value() )
		return false;

	if( ColliderOperations::AddCorner( shape, *point ) )
	{
		Apply( "Add Collider Corner", shape );
		m_Corner = point;
	}
	else
	{
		m_Message = shape.hull.GetMesh().GetCornerCount() >= ColliderOperations::kMaxCorners ? "It already has as many corners as it can" : "That place is already inside";
	}
	return true;
}

bool ColliderPanel::PickShape( const ScreenProjection& projection, Vec2 pixel )
{
	Vec3 origin;
	Vec3 direction;
	if( !projection.GetPixelRay( pixel, origin, direction ) )
		return false;

	u32   pickedBody  = GetBodyIndex();
	u32   pickedShape = GetShapeIndex();
	float nearest     = FLT_MAX;
	for( u32 body = 0; body < GetData().bodies.size(); ++body )
	{
		for( u32 i = 0; i < GetData().bodies[body].shapes.size(); ++i )
		{
			RayHit                 hit;
			RigidTransform         pose;
			const unique<Collider> collider = MakeCollider( GetData().bodies[body].shapes[i], Vec3::V_One, pose );
			if( RaycastTransformed( *collider, pose, Ray( origin, direction ), nearest, hit ) )
			{
				pickedBody  = body;
				pickedShape = i;
				nearest     = hit.distance;
			}
		}
	}
	const bool bSame = pickedBody == GetBodyIndex() && pickedShape == GetShapeIndex() && m_Joints.GetSelected() == nullptr;
	if( nearest == FLT_MAX || bSame )
		return false;

	SelectShape( pickedBody, pickedShape );
	return true;
}

void ColliderPanel::DeleteSelectedCorner()
{
	if( !HasSelectedCorner() )
		return;

	ColliderShape shape = *GetShape();
	if( ColliderOperations::DeleteCorner( shape, *m_Corner ) )
	{
		Apply( "Delete Collider Corner", shape );
		m_Corner.reset();
	}
	else
	{
		m_Message = "Without it there is no solid left";
	}
}

bool ColliderPanel::HasGizmoTarget() const
{
	if( !m_bShown || GetShape() == nullptr )
		return false;

	return m_Joints.GetSelected() != nullptr || m_CutPose.has_value() || !HasHull() || HasSelectedCorner();
}

RigidTransform ColliderPanel::GetGizmoPlace() const
{
	if( m_Joints.GetSelected() != nullptr )
		return m_Joints.GetSelected()->place;
	if( m_CutPose.has_value() )
		return *m_CutPose;

	return HasHull() ? RigidTransform( *m_Corner, Quat::V_Identity ) : GetShape()->pose;
}

bool ColliderPanel::GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const
{
	if( !HasGizmoTarget() )
		return false;

	const RigidTransform place = GetGizmoPlace();
	outTransform               = ScaledTransform( TransformPoint( toWorld, place.position ), GetScaledTransformFromMatrix44( toWorld ).rotation * place.rotation, Vec3::V_One );
	return true;
}

void ColliderPanel::SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform )
{
	if( !HasGizmoTarget() || !toWorld.IsInvertible() )
		return;

	const Quat           turn     = GetScaledTransformFromMatrix44( toWorld ).rotation;
	const Vec3           position = TransformPoint( Inverse( toWorld ), transform.position );
	const RigidTransform place( position, Normalize( turn.Inverse() * transform.rotation ) );
	if( m_Joints.GetSelected() != nullptr )
	{
		m_Joints.MoveSelected( place );
		return;
	}
	if( m_CutPose.has_value() )
	{
		m_CutPose = place;
		return;
	}
	if( !HasHull() )
	{
		ColliderShape shape = *GetShape();
		shape.pose          = place;
		ApplyLive( "Move Shape", shape );
		return;
	}

	// Note: Each frame applies the whole move to the shape as it was at the start, so a corner that goes through the collider can come back
	if( !m_Model.IsLiveEditing() )
	{
		m_DragStart  = *GetShape();
		m_DragCorner = *m_Corner;
	}

	ColliderShape shape = m_DragStart;
	if( ColliderOperations::MoveCorner( shape, m_DragCorner, position ) )
	{
		ApplyLive( "Move Collider Corner", shape );
		m_Corner = position;
	}
}
