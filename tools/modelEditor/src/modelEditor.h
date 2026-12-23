#pragma once

#include "animationPanel.h"
#include "assetFolders.h"
#include "colliderPanel.h"
#include "editableModel.h"
#include "materialPanel.h"
#include "modelOperations.h"
#include "modelSelection.h"
#include "viewPresets.h"

#include <app/editor/editorShell.h>
#include <core/math/boundingBox.h>
#include <core/math/quaternion.h>
#include <core/math/scaledTransform.h>
#include <core/model/skeleton.h>

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class Entity;
class FreeCameraComponent;
class OrbitCameraComponent;

enum class CameraMode
{
	Orbit,
	Free
};

// An editor for one model at a time, drawn in a hidden preview level with a camera, a sun and a ground
class ModelEditor : public EditorShell
{
public:
	explicit ModelEditor( const EditorConfig& config );
	~ModelEditor() override;

	// Note: The .gmodel of that name, or else the .obj or .fbx imported. The project's, or else the last extra folder's with one
	bool OpenModel( std::string_view modelName );

	// Note: Into the models of that assets folder. Export takes .obj or .fbx from the name, .fbx without one
	bool SaveModelAs( std::string_view name, const std::string& folder );
	bool ExportModel( std::string_view name, const std::string& folder );

	void NewModel();

	void FrameModel();

	// Note: Orbit is the start
	CameraMode GetCameraMode() const { return m_CameraMode; }
	void       SetCameraMode( CameraMode mode );

	// Note: Turns the orbit camera to look along an axis, orthographic until it is turned away, like Blender's
	// numpad views. The free camera gives way to the orbit one
	void       SetView( ViewPreset view );
	ViewPreset GetView() const { return m_View; }

	void ToggleOrthographic();
	bool IsOrthographic() const;

	// Note: Selection that no longer exists is cleared
	bool ApplyEdit( std::string_view label, const std::function<bool( EditableModelSource& )>& edit );

	// Note: edit runs on each mesh's geometry and returns whether it changed it, then false when it changed none
	bool ApplyToEveryGeometry( std::string_view label, const std::function<bool( PolygonMesh& )>& edit );

	// Note: False for a bone without a mesh
	bool ApplyGeometryEdit( std::string_view label, int bone, const std::function<bool( PolygonMesh& )>& edit );
	bool Undo();
	bool Redo();

	bool ApplyPendingTransform();

protected:
	void DrawMenus() override;
	void DrawPanels() override;
	void BuildDockLayout( u32& viewportNode ) override;
	bool GetGizmoTarget( ScaledTransform& outTransform ) const override;
	void SetGizmoTarget( const ScaledTransform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

	bool AllowsBoxSelect() const override { return true; }
	void OnViewportBoxSelected( Vec2 from, Vec2 to ) override;
	void OnViewportContextClicked( Vec2 pixel, Vec2 screen ) override;

	bool DrawViewportOverlay( Vec2 position, Vec2 size ) override;

public:
	SelectionMode GetSelectionMode() const { return m_SelectionMode; }

	// Note: Drops a vertex, edge or face, which the new mode doesn't pick, and goes to Edit mode
	void SetSelectionMode( SelectionMode mode );

	EditorMode GetEditorMode() const { return m_EditorMode; }

	// Note: Drops a vertex, edge or face, which Object mode doesn't pick
	void SetEditorMode( EditorMode mode );

	// Note: Shift adds to the selection, or takes off what is already in it, like Blender
	void SelectAll();
	void ClearSelection();

private:
	// Note: The gizmo moves the selected bones, with the meshes they carry, rather than vertices
	bool MovesSelectedBone() const;

	// Note: Makes the bone the only one selected, -1 for none
	void SelectBone( int bone );

	// Note: With nothing else, a sub-mesh of it when it is not -1
	void SelectOnly( int bone, int subMeshIndex = -1 );
	void ToggleBone( int bone );
	bool IsBoneSelected( int bone ) const;

	// Note: The selected bones without a selected parent, which move their children along
	std::vector<u32> GetMovedBones() const;

	// Note: Each joint's bone as drawn, in the model's posed space, from its parent joint to it. A joint without one is
	// only a place, from and to both at it
	struct BoneSegment
	{
		u32  bone;
		Vec3 from;
		Vec3 to;
	};
	std::vector<BoneSegment> GetBoneSegments() const;

	// Note: The drawn bone within a few pixels, -1 for none or while bones aren't drawn
	int FindBoneAt( Vec2 pixel ) const;

	// Note: The camera's, for points placed in the world by matrix
	ScreenProjection GetModelProjection( const Matrix44& matrix ) const;

	// Note: Of the whole model as drawn at rest, to tell what a rectangle sees
	DepthMap         BuildViewDepthMap( const BoundingBox2D& area ) const;
	std::vector<u32> FindSeenPolygons( const DepthMap& depthMap ) const;

	// Note: A hidden mesh isn't drawn or selectable, its row's eye shows it again
	bool IsMeshHidden( int bone ) const;
	void SetMeshHidden( int bone, bool bHidden );

	void    CreatePreviewScene();
	void    ShowModel();
	void    PlaceSunAndGround();
	Entity* FindPreviewEntity( u64 id ) const;

	void FitFreeCamera( FreeCameraComponent& free ) const;

	// Note: nullptr while the free camera is used
	OrbitCameraComponent* GetOrbitCamera() const;

	// Note: A view turned away from its preset becomes User, and perspective again when the preset made it orthographic
	void UpdateView();

	// Note: In the view's plane through the origin while orthographic, the floor's for User
	void DrawGrid();

	// Note: Identity once applied
	ScaledTransform GetPendingTransform() const;
	void            SetPendingTransform( const ScaledTransform& transform );

	// Note: After the pending transform
	BoundingBox GetShownBoundingVolume() const;
	void        ClampSelection();

	// Note: The selection kept on what is left, and the edited model shown
	void OnModelEdited();

	struct ElementSelection
	{
		std::vector<u32>         vertices;
		std::vector<PolygonEdge> edges;
		std::vector<u32>         faces;

		bool IsEmpty() const { return vertices.empty() && edges.empty() && faces.empty(); }
	};

	// Note: Of every mesh
	void ClearElementSelection();
	bool HasElementSelection() const;

	ElementSelection TakeActiveElements();
	void             SetActiveElements( ElementSelection elements );

	// Note: Makes bone's mesh the active one, keeping the other meshes' elements
	void ActivateElementMesh( int bone );

	// Note: When the active mesh has no elements selected and another has, that one becomes active
	void PickActiveElementMesh();

	// Note: Whether the mesh on the bone has selected elements, active or not
	bool HasElementsIn( int bone ) const;

	enum class RowClick
	{
		Replace,
		Toggle,
		Add,
	};
	void SelectWholeMesh( int bone, RowClick click );

	// Note: Runs fn with each mesh in turn as the active one, its elements the selected ones, so fn sees only that mesh.
	// bAllShown takes every shown mesh, otherwise the meshes with elements selected. The active one goes last and stays
	void ForEachEditedMesh( bool bAllShown, const std::function<void()>& fn );

	// Note: As one undo step
	void ApplyToEachMesh( const std::function<void()>& edit );

	// Note: Each mesh with elements selected and those elements, the active one last
	std::vector<std::pair<int, ElementSelection>> GetElementMeshes() const;
	std::vector<u32>                              GetElementPositions( int bone, const ElementSelection& elements ) const;
	u64                                           CountSelectedPositions() const;

	// Note: What the gizmo moves in Edit mode, each mesh's positions by bone
	std::vector<std::pair<int, std::vector<u32>>> GetMovedPositions() const;

	// Note: Every element of the active mesh, as the selection mode picks them
	void SelectAllInMesh();

	// Note: Where a bone's mesh is drawn, with the pending transform
	Matrix44 GetBoneDrawMatrix( int bone ) const;

	const PolygonMesh* GetSelectedGeometry() const;

	// Note: The draw data's copy of the mesh the bone carries, nullptr for none
	const MeshData* GetDrawMesh( int bone ) const;

	// Note: Its place in the model, then the pending transform
	Matrix44 GetSelectedBoneMatrix() const;

	ScreenProjection GetScreenProjection() const;

	// Note: The shared positions the gizmo moves
	std::vector<u32> GetSelectedPositions() const;

	// Note: Keeps the selection on what the edit leaves
	bool RenameBone( int bone, const std::string& name );
	bool DeleteBone( int bone );
	bool SetSubMeshMaterial( int bone, int subMeshIndex, const std::string& materialSlot );
	bool SplitSubMesh( int bone, int subMeshIndex );
	void RequestRename( int bone );

	// Note: True once one of them made an edit
	bool DrawMaterialChoices( int bone, int subMeshIndex );
	bool DrawBoneContextMenu( int bone );
	bool DrawSubMeshContextMenu( int bone, int subMeshIndex );

	void DrawModelPanel();
	void DrawModelContents();
	void DrawSkeletonButtons();

	// Note: The meshes', or the skeleton's. True once an edit was made, then the rest wait for the next frame
	bool DrawRows( bool bSkeleton );
	bool DrawBoneRow( int bone, bool bSkeleton );
	bool DrawSubMeshRows( int bone );

	std::vector<int> GetRowChildren( int bone, bool bSkeleton ) const;
	std::string      GetRowName( int bone ) const;
	std::string      GetRowLabel( int bone ) const;

	// Note: Empty for anything but a primitive whose sizes can still change
	const char* GetShapeName( int bone ) const;

	bool IsRowSelected( int bone ) const;
	bool IsSelectionInside( int bone ) const;

	// Note: Like Explorer, Ctrl adds the row or takes it off and Shift selects the rows from the last one clicked
	void OnRowClicked( int bone );

	// Note: While Shift is held, the rows from the last one clicked as shown last frame, bone last as it becomes active
	std::vector<int> GetRowRange( int bone ) const;

	// Note: Around the shape's name in the row just drawn, like a tag
	void DrawShapeFrame( int bone ) const;
	void DrawRowEye( int bone );

	void DrawStatistics();
	void DrawCounts() const;

	// Note: Save As and Export share it, each asking for a name
	void DrawNamePopup();

	// Note: Those the exported file needs and its folder doesn't have
	void ShowMissingFiles( const std::string& path );
	bool OpenFile( std::string_view path );
	// Note: On the face when it has corners, else at position
	void DrawAddMenuItems( const Vec3& position, const std::vector<Vec3>& face = {} );
	void DrawContextMenu();

	// Note: The shown face under the pixel, -1 for none
	void FindContextFace( Vec2 pixel );

	// Note: In the shown model's space, empty without one
	std::vector<Vec3> GetContextFaceCorners() const;
	void              DrawContextFace( const Matrix44& transform );
	void              DrawHelpMenu();
	void              DrawShortcuts();

	// Note: On the plane through the origin facing the view most, like the grid in an orthographic view, in the shown
	// model's space. The origin when the plane is behind the camera or seen edge on
	Vec3 GetAddPosition( Vec2 pixel ) const;

	// Note: What Delete removes: the selected vertices, edges, faces or sub-mesh in Edit mode, the selected meshes and
	// bones in Object mode
	bool CanDeleteSelection() const;
	void DeleteSelection();

	// Note: The selected positions, all into one or each linked group into its own
	void MergeSelection( bool bCollapse );

	// Note: The selected vertices on the same spot into one, and the faces left doubled on them out
	void WeldSelection();

	// Note: The selected faces, left selected with the gizmo on Translate to move them out
	void ExtrudeSelection( bool bIndividual );

	// Note: The selected quads cut into bands, which stay selected
	void SubdivideSelection();
	void DrawRenamePopup();

	void DrawInspector();
	void DrawInspectorContents();
	void DrawSelectionProperties();
	void DrawElementProperties();
	void DrawVertexProperties( u32 vertex ) const;
	void DrawFaceProperties( u32 face );
	void DrawSubMeshProperties();
	void DrawBoneProperties();
	void DrawNameField( int bone );
	void DrawTransformTools();
	void DrawSelectionOperations();
	void DrawFaceOperations( const std::vector<std::pair<int, ElementSelection>>& elementMeshes );
	void DrawSmoothingOperations();
	void DrawBoneOperations( int bone );
	void DrawFlatAngle();

	// Note: The active mesh's selected faces, what they become stays selected
	void MergeFlatFacesInMesh();
	void TriangulateInMesh();

	void DrawAssetPanel();
	void DrawColliderPanel();

	// Note: The model's place under the pixel, in its own space
	std::optional<Vec3> GetSurfacePoint( const PickResult& result, Vec2 pixel ) const;

	void DrawAssetTools();

	// Note: Plays the shown clip and gives the preview its pose
	void UpdateAnimation();

	// Note: The Timeline and the material popups, which edit the model themselves
	void DrawEditingPanels();

	bool IsTestPosing() const;
	void SetTestPose( bool bOn );

	// Note: Each bone to its matrix in the model, keyed at the current frame while a clip is shown
	void MoveBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices, const char* verb );

	// Note: "Mesh", "Bone" or "Group"
	const char* GetBoneKind( int bone ) const;

	// Note: For the undo step, like "Bones"
	std::string GetMovedName( const std::vector<u32>& bones ) const;

	void DrawBoneTransformTools();

	void DrawWeightTools();

	void DrawWeights( const Matrix44& transform );

	// Note: kNoIndex for a root at rootPosition, in the shown model's space
	void AddBoneUnder( u32 parent, const Vec3& rootPosition = Vec3::V_Zero );

	// Note: Object mode's armature tools, like Blender's. The active bone is the selected one, the others are the rest
	// of the selection
	void ExtrudeBone();
	bool CanParentToActive() const;
	void ParentToActive();
	bool CanClearParent() const;
	void ClearParent();

	// Note: Besides the active one
	bool IsOtherMeshSelected() const;

	// Note: The other selected meshes into the active one. Weld also merges the vertices they share and takes out the
	// faces left doubled on them, like two caps where cylinders meet
	bool CanJoin() const;

	// Note: The active mesh's pivot, its bone, moved while the mesh stays. Only for a mesh that isn't skinned
	bool CanMovePivot() const;
	void SetPivot( const char* label, const std::function<Matrix44( const ModelSource&, u32 )>& getPivot );
	void PivotToSelection();
	void DrawPivotMenuItems();
	void JoinSelection( bool bWeld );
	bool CanSkinToActive() const;
	void SkinToActive();
	bool CanSetAutomaticWeights() const;
	void SetAutomaticWeights();
	void SymmetrizeBones();
	void DrawParentMenuItems();

	// Note: Edit mode's selected vertices, or the selected mesh's or sub-mesh's, all on one bone
	void BindSelectionToBone( u32 bone );

	// Note: With Blender's sizes, as a new mesh at position or sitting on the face, selected. The Inspector changes its
	// sizes afterwards
	void AddPrimitive( PrimitiveShape shape, const Vec3& position, const std::vector<Vec3>& face = {} );

	// Note: The selected mesh's sizes while it is still a primitive
	void DrawPrimitiveProperties( int bone );

	void DrawDebugShapes();
	void DrawMeshDebug( const Matrix44& transform );

	// Note: The selected mesh's polygon sides over its surface, hidden behind it, so Edit mode shows what can be picked
	void DrawWireframe( const Matrix44& transform );

	void DrawSkeleton( const Matrix44& transform );
	void DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected );
	void DrawElementHighlight( const Matrix44& transform );
	void DrawNormals( const Matrix44& transform );

	EditableModel  m_Model;
	AnimationPanel m_AnimationPanel{ m_Model };
	ColliderPanel  m_ColliderPanel{ m_Model };
	MaterialPanel  m_MaterialPanel{ m_Model };

	// Note: The orbit's distance is kept while flying
	CameraMode m_CameraMode        = CameraMode::Orbit;
	float      m_OrbitDistance     = 5.0f;
	ViewPreset m_View              = ViewPreset::User;
	bool       m_bAutoOrthographic = false;

	u64 m_CameraId = 0;
	u64 m_ModelId  = 0;
	u64 m_SunId    = 0;
	u64 m_GroundId = 0;

	// Note: -1 when nothing is selected, a bone carrying a mesh selects all its sub-meshes. The selected bone is the
	// active one, Object mode can select others beside it
	EditorMode       m_EditorMode      = EditorMode::Object;
	SelectionMode    m_SelectionMode   = SelectionMode::Face;
	int              m_SelectedBone    = -1;
	int              m_SelectedSubMesh = -1;
	std::vector<int> m_OtherSelectedBones;

	// Note: In the selected bone's mesh, sorted, the vertices shared positions and the faces polygons
	std::vector<u32>         m_SelectedVertices;
	std::vector<PolygonEdge> m_SelectedEdges;
	std::vector<u32>         m_SelectedFaces;

	// Note: Edit mode edits every shown mesh, these are the others with elements selected, by bone. The selected bone's
	// mesh is the active one, its elements are the ones above
	std::map<int, ElementSelection> m_OtherElements;

	// Note: Like Blender's X-ray, a rectangle also selects what is hidden behind the model
	bool m_bSelectThrough = false;

	// Note: Set by a click in the Viewport, the Model panel then opens to the picked mesh once
	bool m_bRevealSelection = false;

	struct SelectionDrag
	{
		ScaledTransform start;
		ScaledTransform current;

		// Note: Each mesh whose vertices the gizmo moves, in its bone's space
		struct Mesh
		{
			u32               meshIndex = 0;
			Matrix44          matrix;
			std::vector<u32>  positions;
			std::vector<Vec3> startPositions;
			std::vector<u32>  polygons;
		};
		std::vector<Mesh> meshes;

		// Note: The bones the gizmo moves and where each started
		std::vector<u32>      bones;
		std::vector<Matrix44> startBoneMatrices;
	};
	SelectionDrag m_SelectionDrag;

	bool m_bShowGround         = true;
	bool m_bShowGrid           = true;
	bool m_bAffectPivotOnly    = false;
	bool m_bPoseDragging       = false;
	bool m_bShowBoundingVolume = false;
	bool m_bShowNormals        = false;
	bool m_bDebugDrawMesh      = false;
	bool m_bShowWireframe      = true;
	bool m_bDrawSkeleton       = false;

	// Note: The weight view's bone is the last one selected or picked in the Weights section
	bool  m_bShowWeights        = false;
	int   m_WeightBone          = -1;
	float m_AssignWeight        = 1.0f;
	float m_WeightBlend         = 0.25f;
	int   m_SkeletonOpenRequest = 0; // 1 opens every bone row next frame, -1 closes them

	bool                     m_bBoneShapeLoaded = false;
	PolygonMesh              m_BoneShape;
	std::vector<PolygonEdge> m_BoneShapeEdges;

	bool  m_bFrameOnOpen = true;
	float m_NormalLength = 0.02f; // share of the model's size
	enum class NameAction
	{
		None,
		SaveAs,
		Export,
	};
	NameAction  m_NameRequest   = NameAction::None;
	NameAction  m_NameAction    = NameAction::None;
	char        m_FileName[256] = {};
	std::string m_FileFolder;

	// Note: Worked out again only when the file to export changes
	std::string                            m_MissingFilesOf;
	std::vector<AssetFolders::MissingFile> m_MissingFiles;
	bool                                   m_bRenameRequested = false;
	int                                    m_RenameBone       = -1;

	// Note: Where the right click was, on screen, as a place to add at and the face it was on
	bool m_bContextMenuRequested = false;
	Vec2 m_ContextScreen;
	Vec3 m_ContextPosition;
	int  m_ContextMesh    = -1;
	u32  m_ContextPolygon = 0;

	u32                      m_SubdivideCuts = 2;
	ModelOperations::CutAxis m_SubdivideAxis = ModelOperations::CutAxis::Auto;

	// Note: The Model panel's rows in the order shown, for Shift+click to select a range from the anchor
	std::vector<int> m_ShownRows;
	std::vector<int> m_ShownRowsBuilding;
	int              m_RowAnchor = -1;

	bool m_bShowShortcuts = false;

	bool  m_bShowInspectorTab = true;
	char  m_RenameName[128]   = {};
	char  m_BoneName[128]     = {};
	int   m_BoneNameIndex     = -1;
	float m_AutoSmoothAngle   = 30.0f; // deg
	float m_MergeDistance     = 0.0001f;
	float m_FlatAngle         = 1.0f; // deg

	// Note: Euler angles are kept between frames, reading them back from the rotation makes them jump while dragging
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
