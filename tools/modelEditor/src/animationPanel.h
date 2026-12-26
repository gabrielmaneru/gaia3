#pragma once

#include <core/math/matrix.h>
#include <core/math/rigidTransform.h>
#include <core/math/scaledTransform.h>
#include <core/model/animationClip.h>
#include <core/model/skeleton.h>
#include <core/system/types.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

class EditableModel;

// The Timeline tab, which plays the clips of the model and edits their keys. It has the skeleton, posed by the clip that is shown or by
// hand to test the weights
class AnimationPanel
{
public:
	static constexpr const char* kWindow = "Timeline";

	explicit AnimationPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	// Note: Advances the clip and poses the skeleton. Without a clip or a test pose, the model is at rest
	void Update( bool bAllowTestPose );

	// Note: selectedBone is -1 when there is none
	void Draw( int selectedBone );

	// Note: Draws in the Asset tab what the model has animated
	void DrawSummary() const;

	// Note: Null when the model is shown at rest
	const AnimationClip* GetShownClip() const;
	bool                 IsClipShown() const { return GetShownClip() != nullptr; }

	// Note: Whether moving these bones keys them. A clip only moves the ones of the skeleton
	bool CanAutoKey( const std::vector<u32>& bones ) const;
	int  GetCurrentFrame() const;

	// Note: Empty when the model is shown at rest
	const Skeleton& GetSkeleton() const { return m_Skeleton; }

	// Note: The matrix of the bone in the shown pose. At rest, a bound bone is where it was bound
	Matrix44        GetPosedObjectMatrix( u32 bone ) const;
	Matrix44        GetPosedParentMatrix( u32 bone ) const;
	ScaledTransform GetPosedLocal( u32 bone ) const;

	// Note: Moves each bone to its matrix in the model, with keys at the current frame. It is part of the live edit
	void KeyBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices );

	// Note: Like Blender's Pose Position, it poses the bones only to test the weights. It works while no clip is shown, and isn't an edit
	bool IsTestPoseOn() const { return m_bTestPose; }
	bool IsTestPosing() const;
	void SetTestPose( bool bOn );
	void ResetTestPose();
	void MoveTestBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices );

	// Note: Shows the model at rest with these bones moved, until the next Update. Parents have to go first. Does nothing when bones is empty
	void BendBones( const std::vector<std::pair<u32, RigidTransform>>& bones );

private:
	// Note: The indices are -1 when there is no curve
	struct CurveRef
	{
		int layer   = -1;
		int channel = -1;
		int axis    = -1;

		bool operator==( const CurveRef& rhs ) const = default;
	};

	struct ShownCurve
	{
		CurveRef                    ref;
		const AnimationClip::Curve* curve = nullptr;
	};

	enum class CurveDrag
	{
		None,
		Key,
		ArrivingHandle,
		LeavingHandle,
		Time
	};

	// Note: These convert the frames, the values and the slope handles of the selected key to the screen
	struct TimeAxis;
	struct GraphAxes;
	struct KeyHandles;

	// Note: Null when the clip doesn't have that curve
	static const AnimationClip::Curve* FindCurve( const AnimationClip& clip, const CurveRef& ref );
	static AnimationClip::Curve*       FindCurve( AnimationClip& clip, const CurveRef& ref );

	double   GetTicksPerFrame() const;
	int      GetEndFrame( const AnimationClip& clip ) const;
	i64      GetKeyTime( const AnimationClip& clip, int frame ) const;
	i64      GetCurrentKeyTime( const AnimationClip& clip ) const { return GetKeyTime( clip, GetCurrentFrame() ); }
	TimeAxis GetTimeAxis( const AnimationClip& clip, float left, float right ) const;

	// Note: Also stops playing
	void GoToFrame( int frame );
	void PlayOn( double length );
	void PoseTestSkeleton();

	void DrawContents( u32 bone );

	// Note: The .clips that the model uses
	void DrawFilePicker();
	void DrawNewFilePopup();
	void DrawClipPicker();

	// Note: Shows the clip from its start. -1 shows the model at rest
	void ShowClip( int clipIndex );

	void DrawClipButtons();
	void DrawRenamePopup();
	void DrawPlayback( const AnimationClip& clip );
	void DrawEndField( const AnimationClip& clip );
	void DrawKeyButtons( const AnimationClip& clip, u32 bone );

	void DrawKeyTrack( const AnimationClip& clip, u32 bone );
	void DragOnTrack( const AnimationClip& clip, u32 bone, const TimeAxis& axis, float rulerBottom, float keysY );
	void DrawTimeHandle( float top, float bottom, float x ) const;

	// Note: The names and the lines of the marks, over the frames. The one that is being dragged is where the mouse is
	void DrawMarks( const AnimationClip& clip, const TimeAxis& axis, float top, float bottom ) const;

	void DrawMarksTab( const AnimationClip& clip );
	void DrawGroundSpeed( const AnimationClip& clip );
	void DrawMarkList( const AnimationClip& clip );
	void DrawMarkName( const AnimationClip& clip, int mark );
	void DrawFindStepsPopup();
	void DrawFootPicker( const char* label, std::string& foot ) const;
	void DrawMarkTrack( const AnimationClip& clip );
	void DragMark( const AnimationClip& clip, const TimeAxis& axis );

	void DrawCurvesTab( const AnimationClip& clip, u32 bone );
	void DropMissingSelection( const AnimationClip& clip, u32 bone );
	void DrawCurveList( const AnimationClip& clip, u32 bone );
	void DrawCurveRow( const ShownCurve& shown, int property );

	// Note: With bLive, the changes while a field or handle is dragged are one undo step. Otherwise each call is one
	void EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationClip::Curve& )>& edit );

	void DrawSelectedKeyTools( const AnimationClip& clip );
	void DrawInsertAndDelete( const AnimationClip& clip );
	void DrawKeyPlace( const AnimationClip& clip, const AnimationClip::Key& key );
	void DrawInterpolation( const AnimationClip::Curve& curve );
	void DrawSlopes( const AnimationClip::Curve& curve );

	std::vector<ShownCurve> GetShownCurves( const AnimationClip& clip, u32 bone ) const;

	void       DrawCurveGraph( const AnimationClip& clip, u32 bone );
	void       FitCurveRange( const std::vector<ShownCurve>& shown, const TimeAxis& axis );
	KeyHandles GetKeyHandles( const AnimationClip& clip, const GraphAxes& axes ) const;
	void       StartCurveDrag( const std::vector<ShownCurve>& shown, const GraphAxes& axes, const KeyHandles& handles );
	void       DragCurve( const AnimationClip& clip, const GraphAxes& axes, const KeyHandles& handles );
	void       DragHandle( const AnimationClip::Curve& curve, const GraphAxes& axes, const KeyHandles& handles );
	void       DrawCurve( const ShownCurve& shown, const GraphAxes& axes ) const;

	EditableModel& m_Model;

	// Note: At -1 no clip is shown, and the model is at rest
	int      m_ClipIndex = -1;
	bool     m_bPlaying  = false;
	bool     m_bLoop     = true;
	double   m_Time      = 0.0;
	Skeleton m_Skeleton;

	// Note: Read when the list opens
	std::vector<std::string> m_ClipsNames;

	// Note: What is being typed in the New Clips File popup
	char m_FileName[128] = {};
	bool m_bKeepClips    = false;

	// Note: What is being typed in the Rename popup
	char m_RenameName[128] = {};

	// Note: The transform of each bone in its parent, for the test pose
	bool         m_bTestPose = false;
	SkeletonPose m_TestPose;

	// Note: The field keeps the typed text while it is being edited
	bool m_bEditingEndFrame = false;
	int  m_EndFrameEdit     = 0;

	bool m_bAutoKey       = true;
	bool m_bDraggingKey   = false;
	i64  m_DraggedKeyTime = 0;
	int  m_DragFrame      = 0;

	// Note: The mark whose name is being typed, or -1
	int  m_EditedMark    = -1;
	char m_MarkName[128] = {};

	bool  m_bEditingSpeed = false;
	float m_SpeedEdit     = 0.0f;

	// Note: By name, as the bones can change between two uses
	std::string m_Feet[2];

	// Note: -1 when none is dragged
	int m_DraggedMark = -1;

	bool      m_bShowCurves[3][3] = { { true, true, true }, { true, true, true }, { true, true, true } };
	CurveRef  m_SelectedCurve;
	int       m_SelectedKey   = -1;
	CurveDrag m_CurveDrag     = CurveDrag::None;
	float     m_CurveRangeMin = 0.0f;
	float     m_CurveRangeMax = 1.0f;
};
