#include "colliderPanel.h"

#include "assetFolders.h"
#include "editableModel.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/debugDraw.h>
#include <editor/editorStyle.h>
#include <editor/inspector.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <system/resourceManager.h>

#include <imgui.h>

#include <cstring>
#include <filesystem>

using namespace EditorStyle;

namespace
{
const std::vector<const char*> kSideNames = { "+X", "-X", "+Y", "-Y", "+Z", "-Z" };

bool ToolButton( const char* label, const char* tooltip )
{
	const bool bPressed = ImGui::Button( label, ImVec2( -1.0f, 0.0f ) );
	ImGui::SetItemTooltip( "%s", tooltip );
	return bPressed;
}

void ShowWrappedNote( const std::string& text )
{
	ImGui::PushTextWrapPos( 0.0f );
	ImGui::TextDisabled( "%s", text.c_str() );
	ImGui::PopTextWrapPos();
}

// Note: The same size on the screen near or far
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
} // namespace

const ColliderPiece* ColliderPanel::GetPiece() const
{
	const std::vector<ColliderPiece>& pieces = m_Model.GetAsset().collider;
	return pieces.empty() ? nullptr : &pieces[0];
}

bool ColliderPanel::HasSelectedCorner() const
{
	return m_bShown && GetPiece() != nullptr && m_Corner.has_value() && ( m_Model.IsLiveEditing() || ColliderOperations::HasCorner( GetPiece()->hull, *m_Corner ) );
}

bool ColliderPanel::Apply( const char* label, const ColliderPiece& piece )
{
	m_Message.clear();
	return m_Model.ApplyToCollider( label, [&piece]( std::vector<ColliderPiece>& pieces ) {
		pieces.resize( Max( pieces.size(), u64( 1 ) ) );
		pieces[0] = piece;
		return true;
	} );
}

void ColliderPanel::ApplyLive( const char* label, const ColliderPiece& piece )
{
	m_Message.clear();
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveCollider( [&piece]( std::vector<ColliderPiece>& pieces ) { pieces[0] = piece; } );
}

const std::vector<Vec3>& ColliderPanel::GetPoints()
{
	static const std::vector<std::string> kWholeModel;
	const std::vector<std::string>&       meshes = GetPiece() != nullptr ? GetPiece()->settings.meshes : kWholeModel;
	if( m_PointsRevision != m_Model.GetRevision() || m_PointsMeshes != meshes )
	{
		m_Points         = ColliderOperations::GetModelPoints( m_Model.GetAsset(), meshes );
		m_PointsMeshes   = meshes;
		m_PointsRevision = m_Model.GetRevision();
	}
	return m_Points;
}

void ColliderPanel::Generate( const std::vector<std::string>& meshes )
{
	ColliderPiece piece   = GetPiece() != nullptr ? *GetPiece() : ColliderPiece();
	piece.settings.meshes = meshes;
	piece.hull            = ColliderOperations::Generate( ColliderOperations::GetModelPoints( m_Model.GetAsset(), meshes ), piece.settings );
	if( piece.hull.IsEmpty() )
	{
		m_Message = "What it is made from is flat, so there is no solid around it";
		return;
	}
	Apply( "Generate Collider", piece );
}

void ColliderPanel::Draw( const std::vector<std::string>& selectedMeshes )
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

	// Note: An undo or a new shape can leave the corner without its place
	if( m_Corner.has_value() && !HasSelectedCorner() )
	{
		m_Corner.reset();
	}

	DrawGenerate( selectedMeshes );
	if( GetPiece() != nullptr )
	{
		DrawSettings();
		DrawCorners();
		DrawCuts();
		DrawStatistics();
		DrawExport();
	}
	ImGui::End();
}

void ColliderPanel::DrawGenerate( const std::vector<std::string>& selectedMeshes )
{
	if( GetPiece() == nullptr )
	{
		ShowWrappedNote( "A solid with few corners that physics uses instead of the model. It has no hollows" );
	}
	else
	{
		const std::vector<std::string>& meshes = GetPiece()->settings.meshes;
		ShowWrappedNote( meshes.empty() ? "Made from the whole model" : "Made from " + JoinNames( meshes ) );
	}

	if( ToolButton( "Generate from the model", "Makes it again around every mesh, with the corners, fit and flat ends below. Only the pinned corners are kept as they are" ) )
	{
		Generate( {} );
	}
	ImGui::BeginDisabled( selectedMeshes.empty() );
	if( ToolButton( "Generate from the selected meshes", "The same around the meshes selected in Object mode, to leave out what shouldn't collide" ) )
	{
		Generate( selectedMeshes );
	}
	ImGui::EndDisabled();

	if( !m_Message.empty() )
	{
		ImGui::PushTextWrapPos( 0.0f );
		ImGui::TextColored( kColorOrange, "%s", m_Message.c_str() );
		ImGui::PopTextWrapPos();
	}
}

void ColliderPanel::DrawSettings()
{
	ImGui::SeparatorText( "Shape" );
	ColliderPiece piece      = *GetPiece();
	int           maxCorners = static_cast<int>( piece.settings.maxCorners );
	Inspector::PropertyLabel( "Corners" );
	bool bChanged = ImGui::SliderInt( "##Corners", &maxCorners, ColliderOperations::kMinCorners, ColliderOperations::kMaxCorners, "%d", ImGuiSliderFlags_AlwaysClamp );
	ImGui::SetItemTooltip( "How many it can have. More are closer to the model, and slower to collide with. Pinned ones are kept, and flat ends add a few more" );

	bChanged |= Inspector::EditSlider( "Fit", piece.settings.fit, 0.0f, 1.0f );
	ImGui::SetItemTooltip( "0 is inside the model, so things sink into it a little. 1 is around all of it, so they leave a gap" );
	if( !bChanged )
		return;

	piece.settings.maxCorners = static_cast<u32>( maxCorners );
	piece.hull                = ColliderOperations::Generate( GetPoints(), piece.settings );
	if( !piece.hull.IsEmpty() )
	{
		ApplyLive( "Change Collider Shape", piece );
	}
}

void ColliderPanel::DrawCorners()
{
	ImGui::SeparatorText( "Corners" );
	if( ToolButton( "Add where it sticks out most", "Adds the model's point farthest out of the collider, the red one in the Viewport. Press it again for more detail" ) )
	{
		ColliderPiece piece = *GetPiece();
		const Vec3    point = ColliderOperations::FindFarthestPoint( piece.hull, GetPoints() ).point;
		if( ColliderOperations::AddCorner( piece, point ) )
		{
			Apply( "Add Collider Corner", piece );
			m_Corner = point;
		}
		else
		{
			m_Message = piece.hull.GetMesh().GetCornerCount() >= ColliderOperations::kMaxCorners ? "It already has as many corners as it can" : "The whole model is already inside";
		}
	}

	ImGui::Checkbox( "Add with a click", &m_bAddOnClick );
	ImGui::SetItemTooltip( "A click on a part of the model that sticks out, or on the red point, adds a corner there" );

	const u64 pinnedCount = GetPiece()->settings.pinned.size();
	if( pinnedCount > 0 && ToolButton( "Unpin all", "Lets go of every pinned corner, the orange ones, so the shape is made only from the model again" ) )
	{
		ColliderPiece piece = *GetPiece();
		piece.settings.pinned.clear();
		Apply( "Unpin Collider Corners", piece );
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
			m_DragStart  = *GetPiece();
			m_DragCorner = corner;
		}
		ColliderPiece piece = m_DragStart;
		if( ColliderOperations::MoveCorner( piece, m_DragCorner, position ) )
		{
			ApplyLive( "Move Collider Corner", piece );
			m_Corner = position;
		}
	}

	bool bPinned = ColliderOperations::IsPinned( *GetPiece(), *m_Corner );
	if( ImGui::Checkbox( "Pinned", &bPinned ) )
	{
		ColliderPiece piece = *GetPiece();
		ColliderOperations::SetPinned( piece, *m_Corner, bPinned );
		Apply( bPinned ? "Pin Collider Corner" : "Unpin Collider Corner", piece );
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
	ColliderPiece piece    = *GetPiece();
	bool          bChanged = false;
	int           removed  = -1;
	for( u32 i = 0; i < piece.settings.cuts.size(); ++i )
	{
		ImGui::PushID( static_cast<int>( i ) );
		ColliderCut& cut  = piece.settings.cuts[i];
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
		piece.settings.cuts.push_back( ColliderCut{ 3, 0.02f } );
	}
	if( removed >= 0 )
	{
		piece.settings.cuts.erase( piece.settings.cuts.begin() + removed );
	}
	if( !bChanged && !bAdded && removed < 0 )
		return;

	piece.hull = ColliderOperations::Generate( GetPoints(), piece.settings );
	if( piece.hull.IsEmpty() )
		return;

	if( bChanged )
	{
		ApplyLive( "Change Flat End", piece );
	}
	else
	{
		Apply( bAdded ? "Add Flat End" : "Remove Flat End", piece );
	}
}

void ColliderPanel::DrawStatistics()
{
	ImGui::SeparatorText( "Result" );
	const ConvexHull&   hull     = GetPiece()->hull;
	const Vec3          size     = hull.GetBounds().GetSize();
	const float         farthest = ColliderOperations::FindFarthestPoint( hull, GetPoints() ).distance;
	const HalfEdgeMesh& mesh     = hull.GetMesh();
	ImGui::Text( "%u corners, %u faces, %u edges", mesh.GetCornerCount(), mesh.GetFaceCount(), mesh.GetEdgeCount() );
	ImGui::Text( "Volume %.4g m3", hull.GetVolume() );
	ImGui::Text( "The model sticks out %.2f %%", 100.0f * farthest / Max( Max( size.x, size.y ), size.z ) );
	ImGui::SetItemTooltip( "Of the collider's largest side, %.4g m at the red point", farthest );
}

void ColliderPanel::DrawExport()
{
	ImGui::SeparatorText( "Use it" );
	if( m_ExportModel != m_Model.GetName() || m_ExportModelFolder != m_Model.GetFolder() )
	{
		m_ExportModel       = m_Model.GetName();
		m_ExportModelFolder = m_Model.GetFolder();
		m_ExportFolder      = m_ExportModelFolder;
		std::strncpy( m_ExportName, m_ExportModel.c_str(), sizeof( m_ExportName ) - 1 );
	}

	AssetFolders::DrawPicker( m_ExportFolder );
	Inspector::PropertyLabel( "Name" );
	ImGui::InputText( "##Name", m_ExportName, sizeof( m_ExportName ) );
	ImGui::SetItemTooltip( "The name a ColliderComponent of type Hull finds it by. Importing a model brings the collider with its name from the same folder" );
	ImGui::BeginDisabled( m_ExportName[0] == '\0' );
	if( ToolButton( "Export .collider", "Writes it in the folder's colliders, over the one with that name" ) )
	{
		m_Message = Export( m_ExportName, m_ExportFolder ) ? "" : "It couldn't be exported, the log says why";
	}
	ImGui::EndDisabled();

	if( ToolButton( "Remove collider", "Takes it off the model. The exported file stays" ) )
	{
		m_Model.ApplyToCollider( "Remove Collider", []( std::vector<ColliderPiece>& pieces ) {
			pieces.clear();
			return true;
		} );
	}
}

bool ColliderPanel::Export( std::string_view name, const std::string& folder )
{
	if( folder.empty() || GetPiece() == nullptr )
	{
		GAIA_ERROR( "Model Editor: there is no folder or no collider to export {}", name );
		return false;
	}

	std::filesystem::path path = std::filesystem::path( folder ) / "colliders" / std::string( name );
	path.replace_extension( ".collider" );
	if( !ColliderAsset::WriteFile( path.string(), m_Model.GetAsset().collider ) )
	{
		GAIA_ERROR( "Model Editor: failed to write {}", path.string() );
		return false;
	}

	App::GetSession().GetResourceManager().AddFile( path.string() );
	GAIA_INFO( "Model Editor: exported {}", path.string() );
	return true;
}

void ColliderPanel::DrawShapes( const Matrix44& toWorld, const Vec3& eye )
{
	if( !m_bShown || GetPiece() == nullptr )
		return;

	constexpr float kFaceAlpha = 0.18f;
	constexpr float kBackAlpha = 0.25f;

	const ColliderPiece& piece = *GetPiece();
	const ConvexHull     hull  = piece.hull.Transformed( toWorld );
	const HalfEdgeMesh&  mesh  = hull.GetMesh();

	// Note: Only the faces toward the camera are filled, and what is behind them is fainter
	std::vector<bool> bFront;
	for( u32 face = 0; face < mesh.GetFaceCount(); ++face )
	{
		bFront.push_back( hull.GetPlanes()[face].GetSignedDistance( eye ) > 0.0f );
		const std::vector<Vec3> points = mesh.GetFacePoints( face );
		for( u64 i = 1; bFront[face] && i + 1 < points.size(); ++i )
		{
			debugDraw::DrawTriangle( points[0], points[i], points[i + 1], Color::V_Teal.WithAlpha( kFaceAlpha ), false );
		}
	}
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		const HalfEdgeMesh::HalfEdge& halfEdge = mesh.GetHalfEdge( i );
		if( i < halfEdge.twin )
		{
			const bool bSeen = bFront[halfEdge.face] || bFront[mesh.GetHalfEdge( halfEdge.twin ).face];
			debugDraw::DrawLine( mesh.GetCorner( halfEdge.corner ), mesh.GetCorner( mesh.GetEndCorner( i ) ), Color::V_Teal.WithAlpha( bSeen ? 1.0f : kBackAlpha ), false );
		}
	}

	for( u32 i = 0; i < mesh.GetCornerCount(); ++i )
	{
		bool bSeen = false;
		mesh.VisitCorner( i, [&]( u32 halfEdge ) { bSeen |= bFront[mesh.GetHalfEdge( halfEdge ).face]; } );

		const Vec3&  corner    = piece.hull.GetCorners()[i];
		const bool   bSelected = m_Corner.has_value() && corner == *m_Corner;
		const Color& color     = bSelected ? Color::V_White : ( ColliderOperations::IsPinned( piece, corner ) ? Color::V_Orange : Color::V_Teal );
		DrawCornerBox( mesh.GetCorner( i ), eye, color.WithAlpha( bSeen || bSelected ? 1.0f : kBackAlpha ) );
	}

	const ColliderOperations::FarthestPoint farthest = ColliderOperations::FindFarthestPoint( piece.hull, GetPoints() );
	if( farthest.distance > 0.0f )
	{
		DrawCornerBox( TransformPoint( toWorld, farthest.point ), eye, Color::V_Red );
	}
}

bool ColliderPanel::Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface )
{
	if( !m_bShown || GetPiece() == nullptr )
		return false;

	// Note: The nearest to the camera of those under the mouse
	std::optional<Vec3> picked;
	float               nearest = 0.0f;
	for( const Vec3& corner : GetPiece()->hull.GetCorners() )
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
		return false;

	// Note: The red point is picked through the model, as it is drawn
	ColliderPiece                           piece    = *GetPiece();
	const ColliderOperations::FarthestPoint farthest = ColliderOperations::FindFarthestPoint( piece.hull, GetPoints() );
	Vec2                                    place;
	std::optional<Vec3>                     point = surface;
	if( farthest.distance > 0.0f && projection.Project( farthest.point, place ) && ( place - pixel ).Length() < reach )
	{
		point = farthest.point;
	}
	if( !point.has_value() )
		return false;

	if( ColliderOperations::AddCorner( piece, *point ) )
	{
		Apply( "Add Collider Corner", piece );
		m_Corner = point;
	}
	else
	{
		m_Message = piece.hull.GetMesh().GetCornerCount() >= ColliderOperations::kMaxCorners ? "It already has as many corners as it can" : "That place is already inside";
	}
	return true;
}

void ColliderPanel::DeleteSelectedCorner()
{
	if( !HasSelectedCorner() )
		return;

	ColliderPiece piece = *GetPiece();
	if( ColliderOperations::DeleteCorner( piece, *m_Corner ) )
	{
		Apply( "Delete Collider Corner", piece );
		m_Corner.reset();
	}
	else
	{
		m_Message = "Without it there is no solid left";
	}
}

bool ColliderPanel::GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const
{
	if( !HasSelectedCorner() )
		return false;

	outTransform = ScaledTransform( TransformPoint( toWorld, *m_Corner ), Quat(), Vec3::V_One );
	return true;
}

void ColliderPanel::SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform )
{
	if( !HasSelectedCorner() || !toWorld.IsInvertible() )
		return;

	// Note: Each frame starts from the first one, so a corner that passes through the collider comes back out
	if( !m_Model.IsLiveEditing() )
	{
		m_DragStart  = *GetPiece();
		m_DragCorner = *m_Corner;
	}

	const Vec3    position = TransformPoint( Inverse( toWorld ), transform.position );
	ColliderPiece piece    = m_DragStart;
	if( ColliderOperations::MoveCorner( piece, m_DragCorner, position ) )
	{
		ApplyLive( "Move Collider Corner", piece );
		m_Corner = position;
	}
}
