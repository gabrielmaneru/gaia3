#pragma once

#include "editableModel.h"
#include "modelSelection.h"

#include <editor/editorShell.h>
#include <gfx/model/skeleton.h>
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

// Note: -1 for none
struct CurveRef
{
	int layer   = -1;
	int channel = -1;
	int axis    = -1;

	bool operator==( const CurveRef& rhs ) const = default;
};

enum class CurveDrag
{
	None,
	Key,
	ArrivingHandle,
	LeavingHandle,
	Time
};

// An editor for one model at a time, drawn in a hidden preview level with a camera, a sun and a ground
class ModelEditor : public EditorShell
{
public:
	explicit ModelEditor( const EditorConfig& config );
	~ModelEditor() override;

	bool OpenModel( std::string_view modelName );

	// Note: Its materials are only found when their .mtl is in the project
	bool ImportModel( std::string_view path );

	void NewModel();

	void FrameModel();

	// Note: Orbit is the start
	CameraMode GetCameraMode() const { return m_CameraMode; }
	void       SetCameraMode( CameraMode mode );

	// Note: Selection that no longer exists is cleared
	bool ApplyEdit( std::string_view label, const std::function<bool( ModelAsset& )>& edit );

	// Note: False for a bone without a mesh
	bool ApplyGeometryEdit( std::string_view label, int bone, const std::function<bool( PolygonMesh& )>& edit );
	bool Undo();
	bool Redo();

	bool ApplyPendingTransform();

protected:
	void DrawMenus() override;
	void DrawPanels() override;
	void BuildDockLayout( u32& viewportNode ) override;
	bool GetGizmoTarget( Transform& outTransform ) const override;
	void SetGizmoTarget( const Transform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

	bool DrawViewportOverlay( Vec2 position, Vec2 size ) override;
	bool ShowsGizmoMenu() const override { return false; }

public:
	SelectionMode GetSelectionMode() const { return m_SelectionMode; }

	// Note: Drops a vertex, edge or face, which the new mode doesn't pick
	void SetSelectionMode( SelectionMode mode );

private:
	void    CreatePreviewScene();
	void    ShowModel();
	void    PlaceSunAndGround();
	Entity* FindPreviewEntity( u64 id ) const;

	void FitFreeCamera( FreeCameraComponent& free ) const;

	// Note: Identity once applied
	Transform GetPendingTransform() const;
	void      SetPendingTransform( const Transform& transform );

	// Note: After the pending transform
	AABB GetShownBoundingVolume() const;
	void ClampSelection();
	void ClearElementSelection();
	bool HasElementSelection() const;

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

	void DrawBoneRow( int bone, bool& bEdited, bool bSkeleton );
	void DrawModelPanel();
	void DrawStatistics();
	void DrawImportPopup();
	void DrawSaveAsPopup();
	void DrawRenamePopup();

	// Note: The engine's default and error materials can't be edited
	void RequestMaterialEdit( const std::string& materialName );
	void DrawMaterialEditor();

	// Note: Library materials are written to their .mtl straight away, model ones are an undo step
	bool ApplyMaterialEdit();

	// Note: In a .mtl of its own in the project's materials folder
	void RequestNewMaterial( int bone, int subMeshIndex );
	void DrawNewMaterialPopup();
	bool CreateMaterial( const std::string& name, int bone, int subMeshIndex );

	bool DrawTexturePicker( const char* label, std::string& textureName, const char* tooltip );

	void DrawInspector();
	void DrawSelectionProperties();
	void DrawTransformTools();
	void DrawSelectionOperations();
	void DrawAssetPanel();
	void DrawAssetTools();
	void DrawAnimationTools();

	void UpdateAnimation();

	void DrawTimeline();
	void DrawKeyTrack( const AnimationClip& clip, u32 keyBone );

	void DrawTimeHandle( float top, float bottom, float x ) const;

	void DrawCurvesTab( const AnimationClip& shownClip );
	void DrawCurveList( const AnimationClip& clip, u32 bone );
	void DrawSelectedKeyTools( const AnimationClip& clip );
	void DrawCurveGraph( const AnimationClip& clip, u32 bone );

	// Note: One live edit while a field or handle is dragged, otherwise one undo step
	void EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationClip::Curve& )>& edit );

	double GetTicksPerFrame() const;
	int    GetCurrentFrame() const;
	i64    GetCurrentKeyTime() const;

	// Note: nullptr at rest
	const AnimationClip* GetShownClip() const;

	void MoveSelectedBone( const Matrix44& modelMatrix, const char* verb );

	void DrawBoneTransformTools();

	void DrawWeightTools();

	void DrawWeights( const Matrix44& transform );

	// Note: kNoIndex for a root at the model's origin
	void AddBoneUnder( u32 parent );

	// Note: In the shown clip's pose, or where it was bound at rest
	Matrix44  GetPosedObjectMatrix( u32 bone ) const;
	Transform GetPosedLocal( u32 bone ) const;

	void DrawDebugShapes();
	void DrawMeshDebug( const Matrix44& transform );

	void DrawSkeleton( const Matrix44& transform );
	void DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected );
	void DrawElementHighlight( const Matrix44& transform );
	void DrawNormals( const Matrix44& transform );

	EditableModel m_Model;

	// Note: The orbit's distance is kept while flying
	CameraMode m_CameraMode    = CameraMode::Orbit;
	float      m_OrbitDistance = 5.0f;

	u64 m_CameraId = 0;
	u64 m_ModelId  = 0;
	u64 m_SunId    = 0;
	u64 m_GroundId = 0;

	// Note: -1 when nothing is selected, a bone carrying a mesh selects all its sub-meshes
	SelectionMode m_SelectionMode   = SelectionMode::Face;
	int           m_SelectedBone    = -1;
	int           m_SelectedSubMesh = -1;

	// Note: kNoIndex when none, the vertex is a shared position and the face a polygon
	u32         m_SelectedVertex = PolygonVertex::kNoIndex;
	u32         m_SelectedFace   = PolygonVertex::kNoIndex;
	PolygonEdge m_SelectedEdge;
	bool        m_bEdgeSelected = false;

	// Note: Set by a click in the Viewport, the Model panel then opens to the picked mesh once
	bool m_bRevealSelection = false;

	struct SelectionDrag
	{
		Transform         start;
		Transform         current;
		std::vector<u32>  positions;
		std::vector<Vec3> startPositions;
		std::vector<u32>  polygons;

		Matrix44 startBoneMatrix;
	};
	SelectionDrag m_SelectionDrag;

	bool m_bShowGround         = true;
	bool m_bShowBoundingVolume = false;
	bool m_bShowNormals        = false;
	bool m_bDebugDrawMesh      = false;
	bool m_bDrawSkeleton       = true;

	// Note: The weight view's bone is the last one selected or picked in the Weights section
	bool  m_bShowWeights        = false;
	int   m_WeightBone          = -1;
	float m_AssignWeight        = 1.0f;
	int   m_SkeletonOpenRequest = 0; // 1 opens every bone row next frame, -1 closes them

	bool                     m_bBoneShapeLoaded = false;
	PolygonMesh              m_BoneShape;
	std::vector<PolygonEdge> m_BoneShapeEdges;

	// Note: -1 shows the model at rest as it is edited
	int      m_AnimationClip   = -1;
	bool     m_bAnimationPlays = false;
	bool     m_bLoopAnimation  = true;
	double   m_AnimationTime   = 0.0;
	Skeleton m_Skeleton;

	bool m_bAutoKey       = true;
	bool m_bDraggingKey   = false;
	i64  m_DraggedKeyTime = 0;
	int  m_DragFrame      = 0;

	bool      m_ShowCurves[3][3] = { { true, true, true }, { true, true, true }, { true, true, true } };
	CurveRef  m_SelectedCurve;
	int       m_SelectedKey   = -1;
	CurveDrag m_CurveDrag     = CurveDrag::None;
	float     m_CurveRangeMin = 0.0f;
	float     m_CurveRangeMax = 1.0f;

	bool  m_bEditingEndFrame = false;
	int   m_EndFrameEdit     = 0;
	bool  m_bFrameOnOpen     = true;
	float m_NormalLength     = 0.02f; // share of the model's size
	bool  m_bImportRequested = false;
	char  m_ImportPath[512]  = {};
	bool  m_bSaveAsRequested = false;
	char  m_SaveAsPath[512]  = {};
	bool  m_bRenameRequested = false;
	int   m_RenameBone       = -1;

	// Note: The model's material, or the library named here
	bool         m_bMaterialEditRequested = false;
	MaterialData m_EditedMaterial;
	bool         m_bEditingModelMaterial = false;
	std::string  m_EditedLibrary;

	bool  m_bNewMaterialRequested = false;
	char  m_NewMaterialName[64]   = {};
	int   m_NewMaterialBone       = -1;
	int   m_NewMaterialSubMesh    = -1;
	bool  m_bShowInspectorTab     = true;
	char  m_RenameName[128]       = {};
	char  m_BoneName[128]         = {};
	int   m_BoneNameIndex         = -1;
	float m_AutoSmoothAngle       = 30.0f; // deg
	float m_MergeDistance         = 0.0001f;
	float m_FlatAngle             = 1.0f; // deg

	// Note: Euler angles are kept between frames, reading them back from the rotation makes them jump while dragging
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
