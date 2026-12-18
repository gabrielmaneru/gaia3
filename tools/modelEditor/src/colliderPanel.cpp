#include "colliderPanel.h"

#include "assetFolders.h"
#include "editableModel.h"
#include "panelWidgets.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/debugDraw.h>
#include <editor/editorStyle.h>
#include <editor/inspector.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/collider/hullCollider.h>
#include <physics/shapes/collisionHull.h>
#include <system/resourceManager.h>

#include <imgui.h>

#include <cfloat>
#include <cstring>
#include <filesystem>
#include <utility>

using namespace EditorStyle;
using namespace PanelWidgets;

namespace
{
const std::vector<const char*> kSideNames = { "+X", "-X", "+Y", "-Y", "+Z", "-Z" };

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

const std::vector<ColliderPiece>& ColliderPanel::GetPieces() const
{
	return m_Model.GetAsset().collider;
}

u32 ColliderPanel::GetPieceIndex() const
{
	return GetPieces().empty() ? 0 : Min( m_PieceIndex, static_cast<u32>( GetPieces().size() ) - 1 );
}

const ColliderPiece* ColliderPanel::GetPiece() const
{
	return GetPieces().empty() ? nullptr : &GetPieces()[GetPieceIndex()];
}

void ColliderPanel::SelectPiece( u32 index )
{
	m_Model.EndLiveEdit();
	m_PieceIndex = index;
	m_Corner.reset();
	m_CutPose.reset();
	m_Message.clear();
}

bool ColliderPanel::HasSelectedCorner() const
{
	return m_bShown && GetPiece() != nullptr && m_Corner.has_value() && ( m_Model.IsLiveEditing() || ColliderOperations::HasCorner( GetPiece()->hull, *m_Corner ) );
}

bool ColliderPanel::Apply( const char* label, const ColliderPiece& piece )
{
	m_Message.clear();
	return m_Model.ApplyToCollider( label, [this, &piece]( std::vector<ColliderPiece>& pieces ) {
		pieces.resize( Max( pieces.size(), u64( 1 ) ) );
		pieces[GetPieceIndex()] = piece;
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
	m_Model.UpdateLiveCollider( [this, &piece]( std::vector<ColliderPiece>& pieces ) { pieces[GetPieceIndex()] = piece; } );
}

const std::vector<Vec3>& ColliderPanel::GetPoints( const ColliderSettings& settings )
{
	if( m_PointsRevision != m_Model.GetRevision() )
	{
		m_Points.clear();
		m_PointsRevision = m_Model.GetRevision();
	}
	for( const PiecePoints& known : m_Points )
	{
		if( known.meshes == settings.meshes && known.planes == settings.planes )
			return known.points;
	}
	return m_Points.emplace_back( PiecePoints{ settings.meshes, settings.planes, ColliderOperations::GetModelPoints( m_Model.GetAsset(), settings.meshes, settings.planes ) } ).points;
}

void ColliderPanel::Generate( const std::vector<std::string>& meshes )
{
	ColliderPiece piece   = GetPiece() != nullptr ? *GetPiece() : ColliderPiece();
	piece.settings.meshes = meshes;
	piece.hull            = ColliderOperations::Generate( GetPoints( piece.settings ), piece.settings );
	if( piece.hull.IsEmpty() )
	{
		m_Message = "What it is made from is flat or out of its cuts, so there is no solid around it";
		return;
	}
	Apply( "Generate Collider", piece );
}

void ColliderPanel::AddPiece( const std::vector<std::string>& meshes )
{
	ColliderPiece piece;
	piece.settings.meshes = meshes;
	piece.hull            = ColliderOperations::Generate( GetPoints( piece.settings ), piece.settings );
	if( piece.hull.IsEmpty() )
	{
		m_Message = "The selected meshes are flat, so there is no solid around them";
		return;
	}

	SelectPiece( static_cast<u32>( GetPieces().size() ) );
	m_Model.ApplyToCollider( "Add Collider Piece", [&piece]( std::vector<ColliderPiece>& pieces ) {
		pieces.push_back( piece );
		return true;
	} );
}

void ColliderPanel::DeletePiece()
{
	const u32 index = GetPieceIndex();
	SelectPiece( index );
	m_Model.ApplyToCollider( "Delete Collider Piece", [index]( std::vector<ColliderPiece>& pieces ) {
		pieces.erase( pieces.begin() + index );
		return true;
	} );
}

void ColliderPanel::Uncut()
{
	ColliderPiece piece = *GetPiece();
	piece.settings.planes.clear();
	piece.hull = ColliderOperations::Generate( GetPoints( piece.settings ), piece.settings );
	if( !piece.hull.IsEmpty() )
	{
		Apply( "Uncut Collider Piece", piece );
	}
}

void ColliderPanel::StartCut()
{
	SelectPiece( GetPieceIndex() );
	m_CutPose = RigidTransform( GetPiece()->hull.GetBounds().GetCenter(), Quat::V_Identity );
}

Plane ColliderPanel::GetCutPlane() const
{
	return Plane::FromPointAndNormal( m_CutPose->position, m_CutPose->rotation.Rotate( Vec3::V_Up ) );
}

void ColliderPanel::Cut()
{
	ColliderPiece behind;
	ColliderPiece front;
	if( !ColliderOperations::CutInTwo( *GetPiece(), m_Model.GetAsset(), GetCutPlane(), behind, front ) )
	{
		m_Message = "There has to be some of the piece on both sides of the plane";
		return;
	}

	const u32 index = GetPieceIndex();
	SelectPiece( index );
	m_Model.ApplyToCollider( "Cut Collider Piece", [index, &behind, &front]( std::vector<ColliderPiece>& pieces ) {
		pieces[index] = behind;
		pieces.insert( pieces.begin() + index + 1, front );
		return true;
	} );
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

	if( GetPiece() == nullptr )
	{
		m_CutPose.reset();
	}

	DrawOpen();
	DrawPieces( selectedMeshes );
	DrawGenerate( selectedMeshes );
	if( GetPiece() != nullptr )
	{
		DrawSettings();
		DrawCorners();
		DrawCuts();
		DrawPlaneCut();
		DrawPhysics();
		DrawStatistics();
		DrawExport();
	}
	ImGui::End();
}

void ColliderPanel::DrawPieces( const std::vector<std::string>& selectedMeshes )
{
	if( GetPieces().empty() )
		return;

	ImGui::SeparatorText( "Pieces" );
	for( u32 i = 0; i < GetPieces().size(); ++i )
	{
		const ColliderSettings& settings = GetPieces()[i].settings;
		const std::string       source   = settings.meshes.empty() ? "Whole model" : JoinNames( settings.meshes );
		const std::string       label    = std::to_string( i + 1 ) + "  " + source + ( settings.planes.empty() ? "" : ", cut" ) + "##Piece" + std::to_string( i );
		if( ImGui::Selectable( label.c_str(), i == GetPieceIndex() ) )
		{
			SelectPiece( i );
		}
		ImGui::SetItemTooltip( "%.4g m3. What is below is only for the selected piece. A click on another one in the Viewport selects it too", GetPieces()[i].hull.GetVolume() );
	}

	ImGui::BeginDisabled( selectedMeshes.empty() );
	if( ToolButton( "Add from the selected meshes", "One more piece, around the meshes selected in Object mode" ) )
	{
		AddPiece( selectedMeshes );
	}
	ImGui::EndDisabled();
	if( ToolButton( "Delete piece", "Takes the selected piece off the collider. What it was around is left without one" ) )
	{
		DeletePiece();
	}
}

void ColliderPanel::DrawGenerate( const std::vector<std::string>& selectedMeshes )
{
	if( GetPiece() == nullptr )
	{
		ShowWrappedNote( "A solid with few corners that physics uses instead of the model. It has no hollows, so one with them is cut in several pieces" );
	}
	else
	{
		const std::vector<std::string>& meshes = GetPiece()->settings.meshes;
		ImGui::SeparatorText( "Made from" );
		ShowWrappedNote( meshes.empty() ? "The whole model" : JoinNames( meshes ) );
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
	if( ToolButton( "Add where it sticks out most", "Adds the point of its part of the model farthest out of the collider, the red one in the Viewport. Press it again for more detail" ) )
	{
		ColliderPiece piece = *GetPiece();
		const Vec3    point = FindFarthestPoint().point;
		if( ColliderOperations::AddCorner( piece, point ) )
		{
			Apply( "Add Collider Corner", piece );
			m_Corner = point;
		}
		else
		{
			m_Message = piece.hull.GetMesh().GetCornerCount() >= ColliderOperations::kMaxCorners ? "It already has as many corners as it can" : "All it is made from is already inside";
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

void ColliderPanel::DrawPlaneCut()
{
	ImGui::SeparatorText( "Cut in two" );
	if( !m_CutPose.has_value() )
	{
		if( ToolButton( "Cut with a plane", "Shows a plane to move and turn with the gizmo, where the piece will be cut" ) )
		{
			StartCut();
		}
		if( GetPiece() != nullptr && !GetPiece()->settings.planes.empty() && ToolButton( "Forget its cuts", "Makes the piece again from all of what it is made from. The other pieces stay as they are" ) )
		{
			Uncut();
		}
		return;
	}

	// Note: The plane faces up before it is turned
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

	if( ToolButton( "Cut", "Makes a piece from the model on each side, with the same corners and fit" ) )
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
	ColliderPiece piece = *GetPiece();
	if( Inspector::EditFloat( "Density", piece.density, 0.01f ) )
	{
		piece.density = Max( piece.density, 0.0f );
		ApplyLive( "Change Piece Density", piece );
	}
	ImGui::SetItemTooltip( "How heavy it is for its size next to the other pieces. 0 for one that is only there to be touched" );

	bool bOwnFlags = piece.flags.has_value();
	if( ImGui::Checkbox( "Its own flags", &bOwnFlags ) )
	{
		piece.flags = bOwnFlags ? std::optional<CollisionFlags>( CollisionFlags() ) : std::nullopt;
		Apply( "Change Piece Flags", piece );
	}
	ImGui::SetItemTooltip( "What this piece touches. Without them it takes the ones of the ColliderComponent" );
	if( piece.flags.has_value() && Inspector::EditCollisionFlags( *piece.flags ) )
	{
		Apply( "Change Piece Flags", piece );
	}
}

void ColliderPanel::DrawStatistics()
{
	ImGui::SeparatorText( "Result" );
	const ConvexHull&   hull = GetPiece()->hull;
	const HalfEdgeMesh& mesh = hull.GetMesh();
	ImGui::Text( "%u corners, %u faces, %u edges", mesh.GetCornerCount(), mesh.GetFaceCount(), mesh.GetEdgeCount() );
	ImGui::Text( "Volume %.4g m3", hull.GetVolume() );

	BoundingBox bounds;
	float       volume   = 0.0f;
	float       farthest = 0.0f;
	for( const ColliderPiece& piece : GetPieces() )
	{
		bounds.Add( piece.hull.GetBounds() );
		volume += piece.hull.GetVolume();
		farthest = Max( farthest, ColliderOperations::FindFarthestPoint( GetPieces(), GetPoints( piece.settings ) ).distance );
	}
	if( GetPieces().size() > 1 )
	{
		ImGui::Text( "Volume %.4g m3 with all its pieces", volume );
		ImGui::SetItemTooltip( "Where two pieces overlap counts twice" );
	}

	const Vec3 size = bounds.GetSize();
	ImGui::Text( "The model sticks out %.2f %%", 100.0f * farthest / Max( Max( size.x, size.y ), size.z ) );
	ImGui::SetItemTooltip( "Of all the pieces together, %.4g m. It is a share of the collider's largest side", farthest );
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

	// Note: Every folder's, also those another one hides, the project's first
	const ResourceManager&          manager = App::GetSession().GetResourceManager();
	const std::vector<std::string>& folders = manager.GetFolders();
	bool                            bAny    = false;
	for( auto folder = folders.rbegin(); folder != folders.rend(); ++folder )
	{
		const std::vector<ResourceFile> files = manager.GetFiles<ColliderAsset>( *folder );
		if( files.empty() )
			continue;

		bAny = true;
		ImGui::SeparatorText( AssetFolders::GetName( *folder ).c_str() );
		for( const ResourceFile& file : files )
		{
			ImGui::PushID( file.path.c_str() );
			if( ImGui::Selectable( file.name.c_str() ) )
			{
				m_Message = Open( file ) ? "" : "It isn't a valid collider, the log says why";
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
	std::vector<ColliderPiece> opened;
	if( !ColliderAsset::ReadFile( file.path, opened ) )
	{
		GAIA_ERROR( "Model Editor: {} isn't a valid collider", file.path );
		return false;
	}

	SelectPiece( 0 );
	m_Model.ApplyToCollider( "Open Collider", [&opened]( std::vector<ColliderPiece>& pieces ) {
		pieces = opened;
		return true;
	} );
	SetExport( file.name, file.folder );
	return true;
}

// Note: Until another model is opened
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
	ImGui::SetItemTooltip( "The name a ColliderComponent of type Compound finds it by. Importing a model brings the collider with its name from the same folder" );
	ImGui::BeginDisabled( m_ExportName[0] == '\0' );
	if( ToolButton( "Export .collider", "Writes it in the folder's colliders, over the one with that name" ) )
	{
		m_Message = Export( m_ExportName, m_ExportFolder ) ? "" : "It couldn't be exported, the log says why";
	}
	ImGui::EndDisabled();

	if( ToolButton( "Remove collider", "Takes it off the model, with all its pieces. The exported file stays" ) )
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

void ColliderPanel::DrawPiece( const ConvexHull& hull, const Vec3& eye, bool bSelected ) const
{
	constexpr float kFaceAlpha  = 0.18f;
	constexpr float kBackAlpha  = 0.25f;
	constexpr float kOtherAlpha = 0.4f;

	// Note: Only the faces toward the camera are filled, and what is behind them is fainter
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
			const float alpha = ( bSeen ? 1.0f : kBackAlpha ) * ( bSelected ? 1.0f : kOtherAlpha );
			debugDraw::DrawLine( mesh.GetCorner( halfEdge.corner ), mesh.GetCorner( mesh.GetEndCorner( i ) ), Color::V_Teal.WithAlpha( alpha ), false );
		}
	}
}

void ColliderPanel::DrawCutPlane( const Matrix44& toWorld ) const
{
	constexpr float kSize = 0.8f;

	// Note: As large as the piece, with the outline of the cut
	const Plane      plane  = GetCutPlane();
	const ConvexHull hull   = GetPiece()->hull.Transformed( toWorld );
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

void ColliderPanel::DrawShapes( const Matrix44& toWorld, const Vec3& eye )
{
	if( !m_bShown || GetPiece() == nullptr )
		return;

	for( u32 i = 0; i < GetPieces().size(); ++i )
	{
		DrawPiece( GetPieces()[i].hull.Transformed( toWorld ), eye, i == GetPieceIndex() );
	}
	if( m_CutPose.has_value() )
	{
		DrawCutPlane( toWorld );
		return;
	}

	constexpr float kBackAlpha = 0.25f;

	const ColliderPiece& piece = *GetPiece();
	const ConvexHull     hull  = piece.hull.Transformed( toWorld );
	const HalfEdgeMesh&  mesh  = hull.GetMesh();
	for( u32 i = 0; i < mesh.GetCornerCount(); ++i )
	{
		bool bSeen = false;
		mesh.VisitCorner( i, [&]( u32 halfEdge ) { bSeen |= hull.GetPlanes()[mesh.GetHalfEdge( halfEdge ).face].GetSignedDistance( eye ) > 0.0f; } );

		const Vec3& corner    = piece.hull.GetCorners()[i];
		const bool  bSelected = m_Corner.has_value() && corner == *m_Corner;
		Color       color     = ColliderOperations::IsPinned( piece, corner ) ? Color::V_Orange : Color::V_Teal;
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

bool ColliderPanel::Pick( const ScreenProjection& projection, Vec2 pixel, float reach, const std::optional<Vec3>& surface )
{
	if( !m_bShown || GetPiece() == nullptr || m_CutPose.has_value() )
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
		return PickPiece( projection, pixel );

	// Note: The red point is picked through the model, as it is drawn
	ColliderPiece                           piece    = *GetPiece();
	const ColliderOperations::FarthestPoint farthest = FindFarthestPoint();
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

bool ColliderPanel::PickPiece( const ScreenProjection& projection, Vec2 pixel )
{
	Vec3 origin;
	Vec3 direction;
	if( !projection.GetPixelRay( pixel, origin, direction ) )
		return false;

	u32   picked  = GetPieceIndex();
	float nearest = FLT_MAX;
	for( u32 i = 0; i < GetPieces().size(); ++i )
	{
		RayHit hit;
		if( HullCollider( new_shared<CollisionHull>( GetPieces()[i].hull ) ).Raycast( Ray( origin, direction ), nearest, hit ) )
		{
			picked  = i;
			nearest = hit.distance;
		}
	}
	if( picked == GetPieceIndex() )
		return false;

	SelectPiece( picked );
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

bool ColliderPanel::HasGizmoTarget() const
{
	return HasSelectedCorner() || ( m_bShown && GetPiece() != nullptr && m_CutPose.has_value() );
}

bool ColliderPanel::GetGizmoTarget( const Matrix44& toWorld, ScaledTransform& outTransform ) const
{
	if( !HasGizmoTarget() )
		return false;

	const Quat rotation = m_CutPose.has_value() ? GetScaledTransformFromMatrix44( toWorld ).rotation * m_CutPose->rotation : Quat();
	outTransform        = ScaledTransform( TransformPoint( toWorld, m_CutPose.has_value() ? m_CutPose->position : *m_Corner ), rotation, Vec3::V_One );
	return true;
}

void ColliderPanel::SetGizmoTarget( const Matrix44& toWorld, const ScaledTransform& transform )
{
	if( !HasGizmoTarget() || !toWorld.IsInvertible() )
		return;

	if( m_CutPose.has_value() )
	{
		const Quat turn = GetScaledTransformFromMatrix44( toWorld ).rotation;
		*m_CutPose      = RigidTransform( TransformPoint( Inverse( toWorld ), transform.position ), Normalize( turn.Inverse() * transform.rotation ) );
		return;
	}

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
