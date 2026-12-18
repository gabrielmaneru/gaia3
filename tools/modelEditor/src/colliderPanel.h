#pragma once

#include "colliderOperations.h"

#include <core/types.h>
#include <math/matrix.h>
#include <math/rasterizer.h>
#include <math/rigidTransform.h>
#include <math/scaledTransform.h>
#include <math/vector.h>

#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class EditableModel;
struct ResourceFile;

// The Collider tab, which makes the model's collider for physics. While it is shown the Viewport draws the collider, and a
// click there picks its corners, or another of its pieces
class ColliderPanel
{
public:
	static constexpr const char* kWindow = "Collider";

	explicit ColliderPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	// Note: selectedMeshes are the ones it can be made from instead of the whole model, by name
	void Draw( const std::vector<std::string>& selectedMeshes );
	void DrawShapes( const Matrix44& toWorld, const Vec3& eye );

	// Note: surface is the model's place under the pixel, in its own space like the projection's points. False when the
	// click is for the model
	bool Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface );

	// Note: While it is shown
	bool HasSelectedCorner() const;
	void DeleteSelectedCorner();

	// Note: The selected corner, or the plane to cut with while there is one
	bool HasGizmoTarget() const;
	bool GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const;
	void SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform );

	// Note: A .collider in the colliders of that assets folder
	bool Export( std::string_view name, const std::string& folder );

	// Note: In place of the model's, and what is exported next goes over it
	bool Open( const ResourceFile& file );

private:
	const std::vector<ColliderPiece>& GetPieces() const;

	// Note: The selected one, null without any. An undo can leave fewer, and then it is the last one
	const ColliderPiece* GetPiece() const;
	u32                  GetPieceIndex() const;
	void                 SelectPiece( u32 index );

	// Note: As one undo step, or one for all the frames a slider is dragged for
	bool Apply( const char* label, const ColliderPiece& piece );
	void ApplyLive( const char* label, const ColliderPiece& piece );

	// Note: False when it is the selected one or none is there
	bool PickPiece( const ScreenProjection& projection, Vec2 pixel );

	void  Generate( const std::vector<std::string>& meshes );
	void  AddPiece( const std::vector<std::string>& meshes );
	void  DeletePiece();
	void  Uncut();
	void  StartCut();
	void  Cut();
	Plane GetCutPlane() const;

	void DrawPieces( const std::vector<std::string>& selectedMeshes );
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

	// Note: In the world. The ones that aren't selected are only their edges, fainter
	void DrawPiece( const ConvexHull& hull, const Vec3& eye, bool bSelected ) const;
	void DrawCutPlane( const Matrix44& toWorld ) const;

	// Note: Of the part of the model a piece is made from, kept until the model changes
	const std::vector<Vec3>& GetPoints( const ColliderSettings& settings );
	const std::vector<Vec3>& GetPoints() { return GetPoints( GetPiece()->settings ); }

	// Note: Of the selected piece's part of the model, what is farthest out of all the pieces
	ColliderOperations::FarthestPoint FindFarthestPoint() { return ColliderOperations::FindFarthestPoint( GetPieces(), GetPoints() ); }

	struct PiecePoints
	{
		std::vector<std::string> meshes;
		std::vector<Plane>       planes;
		std::vector<Vec3>        points;
	};

	EditableModel& m_Model;
	bool           m_bShown      = false;
	bool           m_bAddOnClick = false;
	u32            m_PieceIndex  = 0;

	// Note: In the model's space, its plane faces up. Only while cutting
	std::optional<RigidTransform> m_CutPose;

	// Note: By its place, as building the hull again numbers the corners again
	std::optional<Vec3> m_Corner;

	// Note: While the gizmo or a field moves the corner, as each frame starts from where it was
	ColliderPiece m_DragStart;
	Vec3          m_DragCorner;

	// Note: What the last click or button couldn't do
	std::string m_Message;

	std::deque<PiecePoints> m_Points;
	u64                     m_PointsRevision = 0;

	char        m_ExportName[128] = {};
	std::string m_ExportModel;
	std::string m_ExportFolder;
	std::string m_ExportModelFolder;
};
