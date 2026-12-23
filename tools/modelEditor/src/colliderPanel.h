#pragma once

#include "colliderOperations.h"
#include "jointPanel.h"

#include <core/math/matrix.h>
#include <core/math/rasterizer.h>
#include <core/math/rigidTransform.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class EditableModel;
struct ResourceFile;

// The Collider tab, which makes the model's collider for physics: its bodies, the shapes of each and the joints between them.
// While it is shown the Viewport draws it, and a click there picks a joint, a corner or another shape
class ColliderPanel
{
public:
	static constexpr const char* kWindow = "Collider";

	explicit ColliderPanel( EditableModel& model )
	    : m_Model( model ), m_Joints( model )
	{
	}

	// Note: selectedMeshes are the ones it can be made from instead of the whole model, by name
	void Draw( const std::vector<std::string>& selectedMeshes, const std::vector<u32>& selectedBones );
	void DrawInViewport( const Matrix44& toWorld, const Vec3& eye );

	// Note: surface is the model's place under the pixel, in its own space like the projection's points. False when the
	// click is for the model
	bool Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface );

	// Note: While it is shown
	bool HasSelectedCorner() const;
	void DeleteSelectedCorner();

	// Note: The selected joint, the plane to cut with, the selected corner, or the whole shape when it isn't a hull
	bool HasGizmoTarget() const;
	bool GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const;
	void SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform );

	// Note: See JointPanel. None while it isn't shown
	std::vector<std::pair<u32, RigidTransform>> GetBentBones() const;

	// Note: A .collider in the colliders of that assets folder
	bool Export( std::string_view name, const std::string& folder );

	// Note: In place of the model's, and what is exported next goes over it
	bool Open( const ResourceFile& file );

private:
	const ColliderData& GetData() const;

	// Note: The selected ones, null without any. An undo can leave fewer, and then they are the last ones
	const ColliderBody*  GetBody() const;
	const ColliderShape* GetShape() const;
	u32                  GetBodyIndex() const;
	u32                  GetShapeIndex() const;

	// Note: False when the selected one is a sphere, a box, a capsule or a cylinder
	bool HasHull() const;
	void SelectShape( u32 body, u32 shape );

	// Note: In the model's space
	RigidTransform GetGizmoPlace() const;

	// Note: As one undo step, or one for all the frames a slider is dragged for
	bool Apply( const char* label, const ColliderShape& shape );
	void ApplyLive( const char* label, const ColliderShape& shape );
	void ApplyBodyLive( const char* label, const ColliderBody& body );

	// Note: False when it is the selected one or none is there
	bool PickShape( const ScreenProjection& projection, Vec2 pixel );

	void  Generate( const std::vector<std::string>& meshes );
	void  AddShape( const std::vector<std::string>& meshes, bool bNewBody );
	void  AddBodiesFromBones( const std::vector<u32>& bones );
	void  DeleteShape();
	void  DeleteBody();
	void  MoveBody( u32 to );
	void  MoveShape( u32 body, u32 shape, u32 toBody );
	void  Uncut();
	void  StartCut();
	void  Cut();
	Plane GetCutPlane() const;

	void DrawBodies( const std::vector<std::string>& selectedMeshes, const std::vector<u32>& selectedBones );
	void DrawBodyRow( u32 body );
	void DrawBonesWithoutBody() const;
	void DrawShapeRow( u32 body, u32 shape );
	void DropShape( u32 body );
	void DrawBody();
	void DrawBoneField();
	void DrawType();
	void DrawSolid();
	void DrawGenerate( const std::vector<std::string>& selectedMeshes );
	void DrawSettings();
	void DrawCorners();
	void DrawCuts();
	void DrawPlaneCut();
	void DrawPhysics();
	void DrawStatistics();
	void DrawExport();
	void DrawOpen();
	void SetExport( std::string_view name, const std::string& folder );

	// Note: In the world. Only the selected one has its faces filled
	void DrawHull( const ConvexHull& hull, const Vec3& eye, float shapeAlpha, bool bSelected ) const;
	void DrawHullCorners( const Matrix44& toWorld, const Vec3& eye );
	void DrawCutPlane( const Matrix44& toWorld ) const;

	// Note: Of the part of the model a shape is made from, kept until the model changes
	const std::vector<Vec3>& GetPoints( const ColliderSettings& settings );
	const std::vector<Vec3>& GetPoints() { return GetPoints( GetShape()->Editor_settings ); }

	// Note: Of the selected shape's part of the model, what is farthest out of all the shapes
	ColliderOperations::FarthestPoint FindFarthestPoint() { return ColliderOperations::FindFarthestPoint( GetData(), GetPoints() ); }

	struct ShapePoints
	{
		std::vector<std::string> meshes;
		std::vector<Plane>       planes;
		std::vector<Vec3>        points;
	};

	EditableModel& m_Model;
	JointPanel     m_Joints;
	bool           m_bShown      = false;
	bool           m_bAddOnClick = false;
	u32            m_BodyIndex   = 0;
	u32            m_ShapeIndex  = 0;

	// Note: The list scrolls to it once, after a click in the Viewport
	bool m_bRevealSelection = false;

	Inspector::ShownAngles m_ShownAngles;

	// Note: In the model's space, its plane faces up. Only while cutting
	std::optional<RigidTransform> m_CutPose;

	// Note: By its place, as building the hull again numbers the corners again
	std::optional<Vec3> m_Corner;

	// Note: While the gizmo or a field moves the corner, as each frame starts from where it was
	ColliderShape m_DragStart;
	Vec3          m_DragCorner;

	// Note: What the last click or button couldn't do
	std::string m_Message;

	std::deque<ShapePoints> m_Points;
	u64                     m_PointsRevision = 0;

	char        m_ExportName[128] = {};
	std::string m_ExportModel;
	std::string m_ExportFolder;
	std::string m_ExportModelFolder;
};
