#pragma once

#include "colliderOperations.h"

#include <core/types.h>
#include <math/matrix.h>
#include <math/rasterizer.h>
#include <math/scaledTransform.h>
#include <math/vector.h>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

class EditableModel;

// The Collider tab, which makes the model's collider for physics. While it is shown the Viewport draws the collider, and a
// click there picks its corners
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
	void ClearSelection() { m_Corner.reset(); }
	void DeleteSelectedCorner();

	bool GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const;
	void SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform );

	// Note: A .collider in the colliders of that assets folder
	bool Export( std::string_view name, const std::string& folder );

private:
	// Note: The model only has one for now, null without it
	const ColliderPiece* GetPiece() const;

	// Note: As one undo step, or one for all the frames a slider is dragged for
	bool Apply( const char* label, const ColliderPiece& piece );
	void ApplyLive( const char* label, const ColliderPiece& piece );

	void Generate( const std::vector<std::string>& meshes );

	void DrawGenerate( const std::vector<std::string>& selectedMeshes );
	void DrawSettings();
	void DrawCorners();
	void DrawCuts();
	void DrawStatistics();
	void DrawExport();

	// Note: Of the meshes the collider is made from, kept until the model changes
	const std::vector<Vec3>& GetPoints();

	EditableModel& m_Model;
	bool           m_bShown      = false;
	bool           m_bAddOnClick = false;

	// Note: By its place, as building the hull again numbers the corners again
	std::optional<Vec3> m_Corner;

	// Note: While the gizmo or a field moves the corner, as each frame starts from where it was
	ColliderPiece m_DragStart;
	Vec3          m_DragCorner;

	// Note: What the last click or button couldn't do
	std::string m_Message;

	std::vector<Vec3>        m_Points;
	std::vector<std::string> m_PointsMeshes;
	u64                      m_PointsRevision = 0;

	char        m_ExportName[128] = {};
	std::string m_ExportModel;
	std::string m_ExportFolder;
	std::string m_ExportModelFolder;
};
