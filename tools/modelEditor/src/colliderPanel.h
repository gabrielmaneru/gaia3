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

// The Collider tab, which edits the model's collider for physics: its bodies, their shapes and the joints between them. While it is shown,
// the Viewport draws the collider, and a click there selects a joint, a corner or another shape
class ColliderPanel
{
public:
	static constexpr const char* kWindow = "Collider";

	explicit ColliderPanel( EditableModel& model )
	    : m_Model( model ), m_Joints( model )
	{
	}

	// Note: A new shape is made from the meshes in selectedMeshes, or from the whole model when it is empty
	void Draw( const std::vector<std::string>& selectedMeshes, const std::vector<u32>& selectedBones );
	void DrawInViewport( const Matrix44& toWorld, const Vec3& eye );

	// Note: surface is the point of the model under the pixel, in the space of the model like the points of the projection. Returns false when the
	// click should select something in the model instead
	bool Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface );

	// Note: Only while the tab is shown
	bool HasSelectedCorner() const;
	void DeleteSelectedCorner();

	// Note: The gizmo moves the selected joint, the cutting plane, the selected corner, or the whole shape when it isn't a hull
	bool HasGizmoTarget() const;
	bool GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const;
	void SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform );

	// Note: See JointPanel::GetBentBones. Empty while the tab isn't shown
	std::vector<std::pair<u32, RigidTransform>> GetBentBones() const;

	// Note: Writes a .collider in the colliders folder of that assets folder
	bool Export( std::string_view name, const std::string& folder );

	// Note: Replaces the model's collider with the one of the file. The next export writes over that file
	bool Open( const ResourceFile& file );

private:
	const ColliderData& GetData() const;

	// Note: The selected body and shape, or null when there are none. When an undo removes them, these are the last ones
	const ColliderBody*  GetBody() const;
	const ColliderShape* GetShape() const;
	u32                  GetBodyIndex() const;
	u32                  GetShapeIndex() const;

	// Note: False when the selected shape is a sphere, a box, a capsule or a cylinder
	bool HasHull() const;
	void SelectShape( u32 body, u32 shape );

	// Note: In the model's space
	RigidTransform GetGizmoPlace() const;

	// Note: Makes one undo step. While a slider is dragged, all its changes are the same step
	bool Apply( const char* label, const ColliderShape& shape );
	void ApplyLive( const char* label, const ColliderShape& shape );
	void ApplyBodyLive( const char* label, const ColliderBody& body );

	// Note: Returns false when there is no shape there or it is already selected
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

	// Note: Draws in the world. Only the selected hull has its faces filled
	void DrawHull( const ConvexHull& hull, const Vec3& eye, float shapeAlpha, bool bSelected ) const;
	void DrawHullCorners( const Matrix44& toWorld, const Vec3& eye );
	void DrawCutPlane( const Matrix44& toWorld ) const;

	// Note: The points of the part of the model that a shape is made from. They are kept until the model changes
	const std::vector<Vec3>& GetPoints( const ColliderSettings& settings );
	const std::vector<Vec3>& GetPoints() { return GetPoints( GetShape()->Editor_settings ); }

	// Note: The point of that part of the model that is farthest out of all the shapes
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

	// Note: Set by a click in the Viewport, for the list to scroll to the selection once
	bool m_bRevealSelection = false;

	Inspector::ShownAngles m_ShownAngles;

	// Note: In the model's space, with the plane facing up. Only set while cutting
	std::optional<RigidTransform> m_CutPose;

	// Note: The position of the corner and not its index, as the indices change each time the hull is made again
	std::optional<Vec3> m_Corner;

	// Note: The shape before a drag of the corner, as each frame applies the whole move to it
	ColliderShape m_DragStart;
	Vec3          m_DragCorner;

	// Note: Says why the last click or button couldn't do anything
	std::string m_Message;

	std::deque<ShapePoints> m_Points;
	u64                     m_PointsRevision = 0;

	char        m_ExportName[128] = {};
	std::string m_ExportModel;
	std::string m_ExportFolder;
	std::string m_ExportModelFolder;
};
