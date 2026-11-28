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
	void DrawNodeRow( int nodeIndex, bool& bEdited );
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

	// Note: Logs this frame's outlines, highlights and normals to the debug draw
	void DrawDebugShapes();
	void DrawMeshDebug( const Matrix44& transform );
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
	};
	SelectionDrag m_SelectionDrag;

	bool  m_bShowGround         = true;
	bool  m_bShowBoundingVolume = false;
	bool  m_bShowNormals        = false;
	bool  m_bDebugDrawMesh      = false;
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
