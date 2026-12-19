#pragma once

#include <core/types.h>
#include <gfx/model/animation.h>
#include <gfx/model/skeleton.h>
#include <math/matrix.h>
#include <math/rigidTransform.h>
#include <math/scaledTransform.h>

#include <functional>
#include <utility>
#include <vector>

class EditableModel;

// The Timeline tab, which plays and keys the model's clips. It has the skeleton posed by the shown clip, or by hand to
// test the weights
class AnimationPanel
{
public:
	static constexpr const char* kWindow = "Timeline";

	explicit AnimationPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	// Note: Plays the clip and poses the skeleton, at rest without a clip or a test pose
	void Update( bool bAllowTestPose );

	// Note: -1 for no bone
	void Draw( int selectedBone );

	// Note: For the Asset tab, what is animated
	void DrawSummary() const;

	// Note: nullptr at rest
	const AnimationClip* GetShownClip() const;
	bool                 IsClipShown() const { return GetShownClip() != nullptr; }
	bool                 IsAutoKeyOn() const { return m_bAutoKey; }
	int                  GetCurrentFrame() const;

	// Note: Empty at rest
	const Skeleton& GetSkeleton() const { return m_Skeleton; }

	// Note: In the shown pose, or where it was bound at rest
	Matrix44        GetPosedObjectMatrix( u32 bone ) const;
	Matrix44        GetPosedParentMatrix( u32 bone ) const;
	ScaledTransform GetPosedLocal( u32 bone ) const;

	// Note: Each bone to its matrix in the model, as part of the live edit, keyed at the current frame
	void KeyBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices );

	// Note: Like Blender's Pose Position, bones posed only to test the weights, while no clip is shown. Not an edit
	bool IsTestPoseOn() const { return m_bTestPose; }
	bool IsTestPosing() const;
	void SetTestPose( bool bOn );
	void ResetTestPose();
	void MoveTestBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices );

	// Note: Shows the model at rest with some bones moved in it, parents first, until the next Update. Nothing without any
	void BendBones( const std::vector<std::pair<u32, RigidTransform>>& bones );

private:
	// Note: -1 for none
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

	// Note: Where the clip's frames, the curves' values and the selected key's slope handles are on screen
	struct TimeAxis;
	struct GraphAxes;
	struct KeyHandles;

	// Note: nullptr when it isn't in the clip
	static const AnimationClip::Curve* FindCurve( const AnimationClip& clip, const CurveRef& ref );
	static AnimationClip::Curve*       FindCurve( AnimationClip& clip, const CurveRef& ref );

	double   GetTicksPerFrame() const;
	int      GetEndFrame( const AnimationClip& clip ) const;
	i64      GetKeyTime( const AnimationClip& clip, int frame ) const;
	i64      GetCurrentKeyTime( const AnimationClip& clip ) const { return GetKeyTime( clip, GetCurrentFrame() ); }
	TimeAxis GetTimeAxis( const AnimationClip& clip, float left, float right ) const;

	// Note: Stops playing
	void GoToFrame( int frame );
	void PlayOn( double length );
	void PoseTestSkeleton();

	void DrawContents( u32 bone );
	void DrawClipPicker();
	void DrawPlayback( const AnimationClip& clip );
	void DrawEndField( const AnimationClip& clip );
	void DrawKeyButtons( const AnimationClip& clip, u32 bone );

	void DrawKeyTrack( const AnimationClip& clip, u32 bone );
	void DragOnTrack( const AnimationClip& clip, u32 bone, const TimeAxis& axis, float rulerBottom, float keysY );
	void DrawTimeHandle( float top, float bottom, float x ) const;

	void DrawCurvesTab( const AnimationClip& clip, u32 bone );
	void DropMissingSelection( const AnimationClip& clip, u32 bone );
	void DrawCurveList( const AnimationClip& clip, u32 bone );
	void DrawCurveRow( const ShownCurve& shown, int property );

	// Note: One live edit while a field or handle is dragged, otherwise one undo step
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

	// Note: -1 shows the model at rest as it is edited
	int      m_ClipIndex = -1;
	bool     m_bPlaying  = false;
	bool     m_bLoop     = true;
	double   m_Time      = 0.0;
	Skeleton m_Skeleton;

	// Note: Each bone's place in its parent while test posing
	bool                         m_bTestPose = false;
	std::vector<ScaledTransform> m_TestPose;

	// Note: The field keeps what is typed while it is in use
	bool m_bEditingEndFrame = false;
	int  m_EndFrameEdit     = 0;

	bool m_bAutoKey       = true;
	bool m_bDraggingKey   = false;
	i64  m_DraggedKeyTime = 0;
	int  m_DragFrame      = 0;

	bool      m_bShowCurves[3][3] = { { true, true, true }, { true, true, true }, { true, true, true } };
	CurveRef  m_SelectedCurve;
	int       m_SelectedKey   = -1;
	CurveDrag m_CurveDrag     = CurveDrag::None;
	float     m_CurveRangeMin = 0.0f;
	float     m_CurveRangeMax = 1.0f;
};
