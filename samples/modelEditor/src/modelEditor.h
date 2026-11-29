#pragma once

#include "editableModel.h"
#include "modelSelection.h"

#include <editor/editorShell.h>
#include <math/boundingBox.h>
#include <math/quaternion.h>
#include <math/transform.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

class Entity;
class FreeCameraComponent;

enum class CameraMode
{
	Orbit,
	Free
};

// Note: One curve of a clip, by its layer, its channel in the layer and its x, y or z. -1 for none
struct CurveRef
{
	int layer   = -1;
	int channel = -1;
	int axis    = -1;

	bool operator==( const CurveRef& rhs ) const = default;
};

// Note: What a drag in the Curves panel's graph moves: a key, one of the selected key's slope handles, or the time
enum class CurveDrag
{
	None,
	Key,
	ArrivingHandle,
	LeavingHandle,
	Time
};

// Note: An editor for one model at a time instead of levels. It draws the model in a hidden preview level the user
// never sees: an orbit camera, the model, a sun and a ground plane. Its panels list the model's meshes and sub-meshes,
// the viewport outlines the selected one, and the Inspector edits the model, a mesh or a sub-mesh. Clicks select a
// vertex, edge, face, sub-mesh or mesh by mode, and the gizmo moves the selected vertices. With nothing selected it
// moves the model entity's transform instead, a pending transform that Apply bakes into the vertices
class ModelEditor : public EditorShell
{
public:
	explicit ModelEditor( const EditorConfig& config );
	~ModelEditor() override;

	// Note: Opens one of the project's models by name, as File > Open lists them
	bool OpenModel( std::string_view modelName );

	// Note: Opens a model file from anywhere. Its materials are only found when their .mtl is in the project
	bool ImportModel( std::string_view path );

	void NewModel();

	// Note: Points the camera at the whole model, from the way it looks
	void FrameModel();

	// Note: Swaps the preview camera between turning around a point and flying freely, keeping where it is and where it
	// looks. Orbit is the start
	CameraMode GetCameraMode() const { return m_CameraMode; }
	void       SetCameraMode( CameraMode mode );

	// Note: Runs an edit as one undo step, then shows the result. Selection that no longer exists is cleared
	bool ApplyEdit( std::string_view label, const std::function<bool( ModelAsset& )>& edit );

	// Note: An edit of one node's geometry, false without changing anything for a node without one
	bool ApplyGeometryEdit( std::string_view label, int nodeIndex, const std::function<bool( PolygonMesh& )>& edit );
	bool Undo();
	bool Redo();

	// Note: Bakes the pending transform into the vertices and resets it
	bool ApplyPendingTransform();

protected:
	void DrawMenus() override;
	void DrawPanels() override;
	void BuildDockLayout( u32& viewportNode ) override;
	bool GetGizmoTarget( Transform& outTransform ) const override;
	void SetGizmoTarget( const Transform& transform ) override;

	// Note: Selects what the mode picks from the clicked polygon, or clears the selection on anything else
	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

	// Note: The Gizmo and Select dropdowns float over the Viewport instead of being menus
	bool DrawViewportOverlay( Vec2 position, Vec2 size ) override;
	bool ShowsGizmoMenu() const override { return false; }

public:
	SelectionMode GetSelectionMode() const { return m_SelectionMode; }

	// Note: Keeps the mesh or sub-mesh selected and drops a vertex, edge or face, which the new mode doesn't pick
	void SetSelectionMode( SelectionMode mode );

private:
	void    CreatePreviewScene();
	void    ShowModel();
	void    PlaceSunAndGround();
	Entity* FindPreviewEntity( u64 id ) const;

	// Note: Sets the free camera's planes from the model's framing distance
	void FitFreeCamera( FreeCameraComponent& free ) const;

	// Note: The pending transform, identity once applied
	Transform GetPendingTransform() const;
	void      SetPendingTransform( const Transform& transform );

	// Note: The model's bounding volume as it is drawn, after the pending transform
	AABB GetShownBoundingVolume() const;
	void ClampSelection();
	void ClearElementSelection();
	bool HasElementSelection() const;

	// Note: The selected node's geometry, nullptr when no node with one is selected
	const PolygonMesh* GetSelectedGeometry() const;

	// Note: From the selected node's geometry's space to the world: its place in the model, then the pending transform
	Matrix44 GetSelectedNodeMatrix() const;

	// Note: Where the selected node's own points land on the render target, through the camera and GetSelectedNodeMatrix
	ScreenProjection GetScreenProjection() const;

	// Note: The shared positions of the selected node's geometry the selection covers, which the gizmo moves, empty when
	// nothing is selected
	std::vector<u32> GetSelectedPositions() const;

	// Note: What the Model panel's menus and the Inspector both do, keeping the selection on what the edit leaves
	bool RenameMesh( int meshIndex, const std::string& name );
	bool DeleteMesh( int meshIndex );
	bool SetSubMeshMaterial( int meshIndex, int subMeshIndex, const std::string& materialSlot );
	bool SplitSubMesh( int meshIndex, int subMeshIndex );
	void RequestRename( int meshIndex );

	// Note: Menu items shared by the right-click menus and the Inspector's lists. True once one of them made an edit
	bool DrawMaterialChoices( int meshIndex, int subMeshIndex );
	bool DrawMeshContextMenu( int meshIndex );
	bool DrawSubMeshContextMenu( int meshIndex, int subMeshIndex );

	// Note: The Model panel's row of a node, its sub-meshes and its children below it
	void DrawNodeRow( int nodeIndex, bool& bEdited, bool bSkeleton );
	void DrawModelPanel();
	void DrawStatistics();
	void DrawImportPopup();
	void DrawSaveAsPopup();
	void DrawRenamePopup();

	// Note: Opens the material editor on a copy of the named material, wherever it is: the model's own or one of its
	// .mtl libraries. The engine's default and error materials can't be edited
	void RequestMaterialEdit( const std::string& materialName );
	void DrawMaterialEditor();

	// Note: Model materials change as an undo step of the model, saved with it. Library ones are updated where they are
	// loaded and written to their .mtl straight away, every model using them sees it
	bool ApplyMaterialEdit();

	// Note: A new library material in the project's materials folder, in a .mtl of its own named after it, given to the
	// sub-mesh and opened in the material editor
	void RequestNewMaterial( int meshIndex, int subMeshIndex );
	void DrawNewMaterialPopup();
	bool CreateMaterial( const std::string& name, int meshIndex, int subMeshIndex );

	// Note: A list of the project's textures to pick from, none included. True when the choice changed
	bool DrawTexturePicker( const char* label, std::string& textureName, const char* tooltip );

	// Note: The Inspector shows the selection's properties, then Transform, then its operations. The Asset tab next to
	// it has the tools for the whole model
	void DrawInspector();
	void DrawSelectionProperties();
	void DrawTransformTools();
	void DrawSelectionOperations();
	void DrawAssetPanel();
	void DrawAssetTools();
	void DrawAnimationTools();

	// Note: Moves the playing clip on by the frame time and hands the preview its pose, once a frame
	void UpdateAnimation();

	// Note: The Timeline panel: the clip and playing and keying it, then two tabs, Keys and Curves. Keys shows the keys
	// of the selected node, or of every node, along the frames: clicking or dragging the track picks a frame, dragging
	// a key moves it there
	void DrawTimeline();
	void DrawKeyTrack( const AnimationClip& clip, u32 keyNode );

	// Note: Where the time is on a track or graph, a line from top to bottom at x with the current frame in a box at
	// the top, over the frame numbers
	void DrawTimeHandle( float top, float bottom, float x ) const;

	// Note: The Timeline's Curves tab, the selected node's curves in the shown clip: which ones show, the graph of their
	// values over the frames, and the selected key's frame, value, interpolation and slopes. In the graph, dragging a
	// key moves it, dragging a handle of the selected key sets its slope, dragging anywhere else picks the frame
	void DrawCurvesTab( const AnimationClip& shownClip );
	void DrawCurveList( const AnimationClip& clip, u32 node );
	void DrawSelectedKeyTools( const AnimationClip& clip );
	void DrawCurveGraph( const AnimationClip& clip, u32 node );

	// Note: Changes the selected curve of the shown clip, as one live edit while a field or handle is dragged, or one
	// undo step. edit returns false when it changed nothing
	void EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationCurve& )>& edit );

	// Note: The shown clip's frame the time is on, and that frame's time in ticks, where keys are set
	double GetTicksPerFrame() const;
	int    GetCurrentFrame() const;
	i64    GetCurrentKeyTime() const;

	// Note: The clip shown, nullptr at rest
	const AnimationClip* GetShownClip() const;

	// Note: Moves the selected bone or group to modelMatrix, see ModelOperations::SetNodeModelMatrix, as one live edit
	// named verb and what it is, like "Rotate Bone"
	void MoveSelectedNode( const Matrix44& modelMatrix, const char* verb );

	// Note: The Transform section of a selected bone or group, its place inside its parent
	void DrawNodeTransformTools();

	// Note: The Weights section, the bones moving the selected vertices and how much, to change, add and normalize
	void DrawWeightTools();

	// Note: Colours every skinned mesh by how much the weight view's bone moves it, blue for none to red for all, like
	// Blender's weight paint view
	void DrawWeights( const Matrix44& transform );

	// Note: Adds a bone under parent, kNoIndex for a root at the model's origin, and selects it. A child carries on from
	// its parent the way the parent's own bone points, or along the parent's Y
	void AddBoneUnder( u32 parent );

	// Note: Where a node is in the model, in the shown clip's pose when one is shown, or else where it was bound when the
	// file has its bind pose
	Matrix44 GetPosedModelMatrix( u32 nodeIndex ) const;

	// Note: Logs this frame's outlines, highlights and normals to the debug draw
	void DrawDebugShapes();
	void DrawMeshDebug( const Matrix44& transform );

	// Note: The skeleton's bones over the model, the engine's bone shape between each joint and its child joints, the
	// selected bone in the selection's blue
	void DrawSkeleton( const Matrix44& transform );
	void DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected );
	void DrawElementHighlight( const Matrix44& transform );
	void DrawNormals( const Matrix44& transform );

	EditableModel m_Model;

	// Note: The orbit's distance is kept while flying, the orbit turns around the point that far ahead when it returns
	CameraMode m_CameraMode    = CameraMode::Orbit;
	float      m_OrbitDistance = 5.0f;

	// Note: The preview level's entities
	u64 m_CameraId = 0;
	u64 m_ModelId  = 0;
	u64 m_SunId    = 0;
	u64 m_GroundId = 0;

	// Note: -1 when nothing is selected. The node is a node of the asset, and the index of its mesh in the draw data, a
	// node alone selects all its sub-meshes. A selected vertex, edge or face also selects the node and sub-mesh it is in,
	// so the Model panel shows where it is
	SelectionMode m_SelectionMode   = SelectionMode::Face;
	int           m_SelectedNode    = -1;
	int           m_SelectedSubMesh = -1;

	// Note: kNoIndex when none, all within the selected node's geometry. The vertex is a shared position, the face a
	// polygon
	u32         m_SelectedVertex = PolygonCorner::kNoIndex;
	u32         m_SelectedFace   = PolygonCorner::kNoIndex;
	PolygonEdge m_SelectedEdge;
	bool        m_bEdgeSelected = false;

	// Note: Set by a click in the Viewport, the Model panel then opens and scrolls to the picked mesh once
	bool m_bRevealSelection = false;

	// Note: A gizmo drag of the selection: where the gizmo started and is now, in the world, the positions it moves
	// with where they started, and the polygons around them, which are smoothed again as they move
	struct SelectionDrag
	{
		Transform         start;
		Transform         current;
		std::vector<u32>  positions;
		std::vector<Vec3> startPositions;
		std::vector<u32>  polygons;

		// Note: For a bone or group, where it was in the model when the drag started
		Matrix44 startNodeMatrix;
	};
	SelectionDrag m_SelectionDrag;

	bool  m_bShowGround         = true;
	bool  m_bShowBoundingVolume = false;
	bool  m_bShowNormals        = false;
	bool  m_bDebugDrawMesh      = false;
	bool  m_bDrawSkeleton       = true;

	// Note: The weight view, and the bone it shows, the last bone selected or picked in the Weights section, -1 for none.
	// m_AssignWeight is what the Weights section's Assign gives a bone
	bool  m_bShowWeights = false;
	int   m_WeightBone   = -1;
	float m_AssignWeight = 1.0f;
	int   m_SkeletonOpenRequest = 0; // 1 opens every bone row next frame, -1 closes them

	// Note: The bone shape, read from the engine's bone model the first time a skeleton is drawn
	bool                     m_bBoneShapeLoaded = false;
	PolygonMesh              m_BoneShape;
	std::vector<PolygonEdge> m_BoneShapeEdges;

	// Note: The clip of the asset shown, -1 shows the model at rest as it is edited. A shown clip poses the model and
	// skeleton at m_AnimationTime seconds, moving on while it plays. m_PoseMatrices are its nodes' model matrices
	int                   m_AnimationClip    = -1;
	bool                  m_bAnimationPlays  = false;
	bool                  m_bLoopAnimation   = true;
	double                m_AnimationTime    = 0.0;
	std::vector<Matrix44> m_PoseMatrices;

	// Note: Moving a bone or group while a clip is shown keys it at the current frame, like 3ds Max's Auto Key. A key
	// dragged along the track is m_DraggedKeyTime, landing on m_DragFrame
	bool m_bAutoKey       = true;
	bool m_bDraggingKey   = false;
	i64  m_DraggedKeyTime = 0;
	int  m_DragFrame      = 0;

	// Note: The Curves tab: which of translation, rotation and scale's x, y and z show, the selected curve and key,
	// -1 for none, what is being dragged, and the values the graph spans, kept still while dragging
	bool      m_ShowCurves[3][3] = { { true, true, true }, { true, true, true }, { true, true, true } };
	CurveRef  m_SelectedCurve;
	int       m_SelectedKey   = -1;
	CurveDrag m_CurveDrag     = CurveDrag::None;
	float     m_CurveRangeMin = 0.0f;
	float     m_CurveRangeMax = 1.0f;

	// Note: The Timeline's End field while it is being typed in
	bool m_bEditingEndFrame = false;
	int  m_EndFrameEdit     = 0;
	std::vector<Matrix44> m_PosePalette;
	bool  m_bFrameOnOpen        = true;
	float m_NormalLength        = 0.02f; // share of the model's size
	bool  m_bImportRequested    = false;
	char  m_ImportPath[512]     = {};
	bool  m_bSaveAsRequested    = false;
	char  m_SaveAsPath[512]     = {};
	bool  m_bRenameRequested    = false;
	int   m_RenameMeshIndex     = -1;

	// Note: The material editor's copy, and where the material lives: the model, or the library named here
	bool         m_bMaterialEditRequested = false;
	MaterialData m_EditedMaterial;
	bool         m_bEditingModelMaterial = false;
	std::string  m_EditedLibrary;

	bool m_bNewMaterialRequested  = false;
	char m_NewMaterialName[64]    = {};
	int  m_NewMaterialMeshIndex   = -1;
	int  m_NewMaterialSubMesh     = -1;
	bool  m_bShowInspectorTab   = true;
	char  m_RenameName[128]     = {};
	char  m_MeshName[128]       = {};
	int   m_MeshNameIndex       = -1;
	float m_AutoSmoothAngle     = 30.0f; // deg
	float m_MergeDistance       = 0.0001f;
	float m_FlatAngle           = 1.0f; // deg

	// Note: Euler angles are kept between frames, reading them back from the rotation makes them jump while dragging
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
