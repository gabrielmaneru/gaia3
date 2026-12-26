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

// An editor for one model at a time. It draws the model in a preview level with a camera, a sun and a ground
class ModelEditor : public EditorShell
{
public:
	explicit ModelEditor( const EditorConfig& config );
	~ModelEditor() override;

	// Note: Opens the .gmodel with that name, or imports the .obj or .fbx. When several folders have it, uses the project's, and then the last
	// extra folder's
	bool OpenModel( std::string_view modelName );

	// Note: Both write in the models folder of that assets folder. Export uses the extension of the name, .obj or .fbx, and .fbx without one
	bool SaveModelAs( std::string_view name, const std::string& folder );
	bool ExportModel( std::string_view name, const std::string& folder );

	void NewModel();

	void FrameModel();

	// Note: The editor starts with the orbit camera
	CameraMode GetCameraMode() const { return m_CameraMode; }
	void       SetCameraMode( CameraMode mode );

	// Note: Turns the orbit camera to look along an axis, like the views of Blender's numpad. The view is orthographic until the camera is turned.
	// The free camera changes to the orbit one
	void       SetView( ViewPreset view );
	ViewPreset GetView() const { return m_View; }

	void ToggleOrthographic();
	bool IsOrthographic() const;

	// Note: Also clears the parts of the selection that don't exist anymore
	bool ApplyEdit( std::string_view label, const std::function<bool( EditableModelSource& )>& edit );

	// Note: Calls edit with the geometry of each mesh. edit returns whether it changed it. Returns false when no mesh changed
	bool ApplyToEveryGeometry( std::string_view label, const std::function<bool( PolygonMesh& )>& edit );

	// Note: Returns false for a bone without a mesh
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

	// Note: Goes to Edit mode, and clears the selected vertices, edges and faces, which another mode can't select
	void SetSelectionMode( SelectionMode mode );

	EditorMode GetEditorMode() const { return m_EditorMode; }

	// Note: Object mode clears the selected vertices, edges and faces, as it can't select them
	void SetEditorMode( EditorMode mode );

	// Note: Selects every mesh, and in Edit mode every element of the meshes that are shown
	void SelectAll();
	void ClearSelection();

private:
	// Note: Whether the gizmo moves the selected bones with their meshes, and not vertices
	bool MovesSelectedBone() const;

	// Note: Selects only this bone, or nothing with -1
	void SelectBone( int bone );

	// Note: Selects only this bone, and one sub-mesh of its mesh when subMeshIndex isn't -1
	void SelectOnly( int bone, int subMeshIndex = -1 );
	void ToggleBone( int bone );
	bool IsBoneSelected( int bone ) const;

	// Note: The selected bones that aren't under another selected bone. The ones under them move with them
	std::vector<u32> GetMovedBones() const;

	// Note: The line of each bone as it is drawn, from its parent joint to its own, in the space of the posed model. For a joint without a parent
	// joint both ends are the same
	struct BoneSegment
	{
		u32  bone;
		Vec3 from;
		Vec3 to;
	};
	std::vector<BoneSegment> GetBoneSegments() const;

	// Note: The bone within a few pixels. Returns -1 when there is none or bones aren't drawn
	int FindBoneAt( Vec2 pixel ) const;

	// Note: The projection of the camera, for points that matrix places in the world
	ScreenProjection GetModelProjection( const Matrix44& matrix ) const;

	// Note: The depth of the whole model at rest, to know what can be seen in a rectangle
	DepthMap         BuildViewDepthMap( const BoundingBox2D& area ) const;
	std::vector<u32> FindSeenPolygons( const DepthMap& depthMap ) const;

	// Note: A hidden mesh isn't drawn and can't be selected. The eye in its row shows it again
	bool IsMeshHidden( int bone ) const;
	void SetMeshHidden( int bone, bool bHidden );

	void    CreatePreviewScene();
	void    ShowModel();
	void    PlaceSunAndGround();
	Entity* FindPreviewEntity( u64 id ) const;

	void FitFreeCamera( FreeCameraComponent& free ) const;

	// Note: Null while the free camera is used
	OrbitCameraComponent* GetOrbitCamera() const;

	// Note: When the camera turns away from a preset, the view becomes User. It is perspective again if the preset made it orthographic
	void UpdateView();

	// Note: In orthographic views the grid is on the plane through the origin that faces the camera. In User it is on the floor
	void DrawGrid();

	// Note: The identity once it is applied
	ScaledTransform GetPendingTransform() const;
	void            SetPendingTransform( const ScaledTransform& transform );

	// Note: Includes the pending transform
	BoundingBox GetShownBoundingVolume() const;
	// Note: Changes what the editor remembers by the index of a bone, after an edit that moved them
	void FollowMovedBones();

	void ClampSelection();

	// Note: Clears the selection of what doesn't exist anymore, and shows the edited model
	void OnModelEdited();

	struct ElementSelection
	{
		std::vector<u32>         vertices;
		std::vector<PolygonEdge> edges;
		std::vector<u32>         faces;

		bool IsEmpty() const { return vertices.empty() && edges.empty() && faces.empty(); }
	};

	// Note: Clears the selected elements of every mesh
	void ClearElementSelection();
	bool HasElementSelection() const;

	ElementSelection TakeActiveElements();
	void             SetActiveElements( ElementSelection elements );

	// Note: Makes the mesh of the bone the active one. The other meshes keep their selected elements
	void ActivateElementMesh( int bone );

	// Note: When the active mesh has no selected elements but another one does, that one becomes the active one
	void PickActiveElementMesh();

	// Note: Whether the mesh of the bone has selected elements, also when it isn't the active one
	bool HasElementsIn( int bone ) const;

	enum class RowClick
	{
		Replace,
		Toggle,
		Add,
	};
	void SelectWholeMesh( int bone, RowClick click );

	// Note: Calls fn once for each mesh, which is the active one during the call, so fn only has to handle one mesh. With bAllShown it uses every
	// mesh that is shown, and otherwise the ones with selected elements. The active mesh goes last and is still the active one
	void ForEachEditedMesh( bool bAllShown, const std::function<void()>& fn );

	// Note: All the edits are one undo step
	void ApplyToEachMesh( const std::function<void()>& edit );

	// Note: The meshes with selected elements, and those elements. The active mesh goes last
	std::vector<std::pair<int, ElementSelection>> GetElementMeshes() const;
	std::vector<u32>                              GetElementPositions( int bone, const ElementSelection& elements ) const;
	u64                                           CountSelectedPositions() const;

	// Note: The positions that the gizmo moves in Edit mode, for the mesh of each bone
	std::vector<std::pair<int, std::vector<u32>>> GetMovedPositions() const;

	// Note: Selects every element of the active mesh, as vertices, edges or faces
	void SelectAllInMesh();

	// Note: The matrix that draws the mesh of the bone, with the pending transform
	Matrix44 GetBoneDrawMatrix( int bone ) const;

	const PolygonMesh* GetSelectedGeometry() const;

	// Note: The mesh of the bone in the draw data, or null when it has none
	const MeshData* GetDrawMesh( int bone ) const;

	// Note: The place of the bone in the model, with the pending transform
	Matrix44 GetSelectedBoneMatrix() const;

	ScreenProjection GetScreenProjection() const;

	// Note: The indices of the positions that the gizmo moves
	std::vector<u32> GetSelectedPositions() const;

	// Note: Keeps the selection of what still exists after the edit
	bool RenameBone( int bone, const std::string& name );
	bool DeleteBone( int bone );
	bool SetSubMeshMaterial( int bone, int subMeshIndex, const std::string& materialSlot );
	bool SplitSubMesh( int bone, int subMeshIndex );
	void RequestRename( int bone );

	// Note: Returns true when a choice made an edit
	bool DrawMaterialChoices( int bone, int subMeshIndex );
	bool DrawBoneContextMenu( int bone );
	bool DrawSubMeshContextMenu( int bone, int subMeshIndex );

	void DrawModelPanel();
	void DrawModelContents();

	// Note: The .skel that the model shares with others
	void DrawSkeletonPicker();
	void DrawNewSkeletonPopup();
	void DrawEditSkeletonButton();
	void FindSkeletonUsers();

	// Note: Opens after an edit that needs the skeleton to be unlocked
	void DrawLockedSkeletonPopup();
	void DrawSkeletonButtons();

	// Note: Draws the rows of the meshes, or the ones of the skeleton. Returns true when one made an edit, and the rest wait for the next frame
	bool DrawRows( bool bSkeleton );
	bool DrawBoneRow( int bone, bool bSkeleton );
	bool DrawSubMeshRows( int bone );

	std::vector<int> GetRowChildren( int bone, bool bSkeleton ) const;
	std::string      GetRowName( int bone ) const;
	std::string      GetRowLabel( int bone ) const;

	// Note: Empty when the mesh isn't a primitive anymore
	const char* GetShapeName( int bone ) const;

	bool IsRowSelected( int bone ) const;
	bool IsSelectionInside( int bone ) const;

	// Note: Like in Windows Explorer, Ctrl adds or removes the row, and Shift selects the rows from the last one that was clicked
	void OnRowClicked( int bone );

	// Note: The rows from the last one clicked to this one, in the order of the last frame. bone goes last, as it becomes the active one
	std::vector<int> GetRowRange( int bone ) const;

	// Note: Draws a frame around the name of the shape in the last row, like a tag
	void DrawShapeFrame( int bone ) const;
	void DrawRowEye( int bone );

	void DrawStatistics();
	void DrawCounts() const;

	// Note: Save As and Export share this popup, as both ask for a name
	void DrawNamePopup();

	// Note: Shows the files that the exported file needs and that its folder doesn't have
	void ShowMissingFiles( const std::string& path );
	bool OpenFile( std::string_view path );
	// Note: Places the new shape on the face when it has corners, and otherwise at position
	void DrawAddMenuItems( const Vec3& position, const std::vector<Vec3>& face = {} );
	void DrawContextMenu();

	// Note: Finds the face under the pixel, in the meshes that are shown. It is -1 when there is none
	void FindContextFace( Vec2 pixel );

	// Note: In the space of the shown model. Empty when there is no face
	std::vector<Vec3> GetContextFaceCorners() const;
	void              DrawContextFace( const Matrix44& transform );
	void              DrawHelpMenu();
	void              DrawShortcuts();

	// Note: The point under the pixel on the plane through the origin that faces the camera the most, in the space of the shown model. The origin
	// when the plane is behind the camera or seen from its side
	Vec3 GetAddPosition( Vec2 pixel ) const;

	// Note: Whether Delete has something to remove. In Edit mode it is the selected vertices, edges, faces or sub-mesh, and in Object mode the
	// selected meshes and bones
	bool CanDeleteSelection() const;
	void DeleteSelection();

	// Note: Merges the selected vertices into one. With bCollapse, each group joined by edges becomes one
	void MergeSelection( bool bCollapse );

	// Note: Merges the selected vertices that are at the same place, and removes the faces that end up repeated
	void WeldSelection();

	// Note: Extrudes the selected faces. They stay selected, with the gizmo in Translate to move them out
	void ExtrudeSelection( bool bIndividual );

	// Note: Cuts the selected quads into bands, which stay selected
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

	// Note: Only the selected faces of the active mesh. The merged faces stay selected
	void MergeFlatFacesInMesh();
	void TriangulateInMesh();

	void DrawAssetPanel();
	void DrawColliderPanel();

	// Note: The point of the model under the pixel, in the space of the model
	std::optional<Vec3> GetSurfacePoint( const PickResult& result, Vec2 pixel ) const;

	void DrawAssetTools();

	// Note: Advances the clip and gives its pose to the preview
	void UpdateAnimation();

	// Note: Draws the Timeline and the popups for materials, which make their own edits
	void DrawEditingPanels();

	bool IsTestPosing() const;
	void SetTestPose( bool bOn );

	// Note: Moves each bone to its matrix in the model. While a clip is shown, sets keys at the current frame
	void MoveBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices, const char* verb );

	// Note: Returns "Mesh", "Bone" or "Group"
	const char* GetBoneKind( int bone ) const;

	// Note: For the name of the undo step, like "Bones"
	std::string GetMovedName( const std::vector<u32>& bones ) const;

	void DrawBoneTransformTools();

	void DrawWeightTools();

	void DrawWeights( const Matrix44& transform );

	// Note: With kNoIndex it adds a root bone at rootPosition, in the space of the shown model
	void AddBoneUnder( u32 parent, const Vec3& rootPosition = Vec3::V_Zero );

	// Note: The tools for bones of Object mode, like Blender's. The active bone is the last one that was selected, and the others are the rest of
	// the selection
	void ExtrudeBone();
	bool CanParentToActive() const;
	void ParentToActive();
	bool CanClearParent() const;
	void ClearParent();

	// Note: Whether another mesh is selected besides the active one
	bool IsOtherMeshSelected() const;

	// Note: Joins the other selected meshes into the active one. Weld also merges the vertices at the same place, and removes the faces that end up
	// repeated, like two caps where two cylinders meet
	bool CanJoin() const;

	// Note: The pivot of the active mesh is its bone. These move it while the mesh stays in place, and only work when the mesh isn't skinned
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

	// Note: Gives the whole weight of the selected vertices to one bone, or of the selected mesh or sub-mesh when no vertex is selected
	void BindSelectionToBone( u32 bone );

	// Note: Adds a new mesh with Blender's default sizes, at position or on the face, and selects it. The Inspector can change its sizes
	void AddPrimitive( PrimitiveShape shape, const Vec3& position, const std::vector<Vec3>& face = {} );

	// Note: The sizes of the selected mesh, while it is still a primitive
	void DrawPrimitiveProperties( int bone );

	void DrawDebugShapes();
	void DrawMeshDebug( const Matrix44& transform );

	// Note: Draws the sides of the polygons of the selected mesh to show what can be picked. The surface hides the ones behind it
	void DrawWireframe( const Matrix44& transform );

	void DrawSkeleton( const Matrix44& transform );
	void DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected );
	void DrawElementHighlight( const Matrix44& transform );
	void DrawNormals( const Matrix44& transform );

	EditableModel  m_Model;
	AnimationPanel m_AnimationPanel{ m_Model };
	ColliderPanel  m_ColliderPanel{ m_Model };
	MaterialPanel  m_MaterialPanel{ m_Model };

	// Note: The distance of the orbit camera doesn't change while flying
	CameraMode m_CameraMode        = CameraMode::Orbit;
	float      m_OrbitDistance     = 5.0f;
	ViewPreset m_View              = ViewPreset::User;
	bool       m_bAutoOrthographic = false;

	u64 m_CameraId = 0;
	u64 m_ModelId  = 0;
	u64 m_SunId    = 0;
	u64 m_GroundId = 0;

	// Note: The selected bone, or -1 when nothing is selected. A bone with a mesh selects all its sub-meshes. This is the active bone, and Object
	// mode can select others too
	EditorMode       m_EditorMode      = EditorMode::Object;
	SelectionMode    m_SelectionMode   = SelectionMode::Face;
	int              m_SelectedBone    = -1;
	int              m_SelectedSubMesh = -1;
	std::vector<int> m_OtherSelectedBones;

	// Note: The selected elements of the selected bone's mesh, sorted. Vertices are indices of positions, and faces are indices of polygons
	std::vector<u32>         m_SelectedVertices;
	std::vector<PolygonEdge> m_SelectedEdges;
	std::vector<u32>         m_SelectedFaces;

	// Note: Edit mode edits every mesh that is shown. These are the selected elements of the other meshes, by bone, and the ones above are of the
	// active mesh
	std::map<int, ElementSelection> m_OtherElements;

	// Note: Like the X-ray toggle of Blender, a rectangle also selects what is hidden behind the model
	bool m_bSelectThrough = false;

	// Note: Set by a click in the Viewport, for the Model panel to scroll to the selected row once
	bool m_bRevealSelection = false;

	struct SelectionDrag
	{
		ScaledTransform start;
		ScaledTransform current;

		// Note: A mesh whose vertices the gizmo moves, in the space of its bone
		struct Mesh
		{
			u32               meshIndex = 0;
			Matrix44          matrix;
			std::vector<u32>  positions;
			std::vector<Vec3> startPositions;
			std::vector<u32>  polygons;
		};
		std::vector<Mesh> meshes;

		// Note: The bones that the gizmo moves, and where each one started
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

	// Note: The bone whose weights are shown is the last one that was selected, or chosen in the Weights section
	bool  m_bShowWeights        = false;
	int   m_WeightBone          = -1;
	float m_AssignWeight        = 1.0f;
	float m_WeightBlend         = 0.25f;
	int   m_SkeletonOpenRequest = 0; // 1 opens every row of a bone in the next frame, and -1 closes them

	bool                     m_bBoneShapeLoaded = false;
	PolygonMesh              m_BoneShape;
	std::vector<PolygonEdge> m_BoneShapeEdges;

	bool  m_bFrameOnOpen = true;
	float m_NormalLength = 0.02f; // Compared to the size of the model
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

	// Note: Only for another program, as the engine plays the clips from their own file
	bool m_bExportClips = false;

	// Note: Read when the list opens
	std::vector<std::string> m_SkeletonNames;

	// Note: The other files with the skeleton, one in each line. Found when it is going to be edited, as it reads every model
	std::string m_SkeletonUsers;
	std::string m_LockedEdit;
	char        m_SkeletonName[128] = {};

	// Note: Only computed again when the file to export changes
	std::string                            m_MissingFilesOf;
	std::vector<AssetFolders::MissingFile> m_MissingFiles;
	bool                                   m_bRenameRequested = false;
	int                                    m_RenameBone       = -1;

	// Note: Where the right click was: on the screen, the position to add a shape at, and the face under it
	bool m_bContextMenuRequested = false;
	Vec2 m_ContextScreen;
	Vec3 m_ContextPosition;
	int  m_ContextMesh    = -1;
	u32  m_ContextPolygon = 0;

	u32                      m_SubdivideCuts = 2;
	ModelOperations::CutAxis m_SubdivideAxis = ModelOperations::CutAxis::Auto;

	// Note: The rows of the Model panel in the order they are shown, for Shift+click to select from the anchor to a row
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

	// Note: The angles are kept between frames, as reading them back from the rotation makes them jump while dragging
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
