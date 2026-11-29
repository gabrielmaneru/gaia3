#include "testHelpers.h"

#include <gfx/model/animation.h>
#include <math/mathHelpers.h>

#include <vector>

namespace
{
constexpr i64 kSecond = AnimationClip::kTicksPerSecond;

AnimationCurve MakeCurve( const std::vector<AnimationKey>& keys )
{
	AnimationCurve curve;
	curve.defaultValue = 7.0f;
	curve.keys         = keys;
	return curve;
}

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b, float epsilon )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], epsilon ) )
			return false;
	}
	return true;
}

// Note: A root at 10 along X with a child 1 above it, the child's translation animated along X from 0 to 4 over a second
ModelSkeleton MakeTwoNodes()
{
	ModelSkeleton skeleton;
	skeleton.nodes.resize( 2 );
	skeleton.nodes[0].restMatrix = Matrix44( Vec4( 1.0f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 1.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 1.0f, 0.0f ), Vec4( 10.0f, 0.0f, 0.0f, 1.0f ) );
	skeleton.nodes[1].parent     = 0;
	skeleton.nodes[1].parts      = TransformParts();
	skeleton.nodes[1].parts->translation = Vec3( 0.0f, 1.0f, 0.0f );
	skeleton.nodes[1].restMatrix = skeleton.nodes[1].parts->ToMatrix44();

	AnimationChannel channel;
	channel.node         = 1;
	channel.property     = "Lcl Translation";
	channel.defaultValue = Vec3( 0.0f, 1.0f, 0.0f );
	channel.curves[0]    = MakeCurve( { AnimationKey{ 0, 0.0f, AnimationKey::kLinear }, AnimationKey{ kSecond, 4.0f, AnimationKey::kLinear } } );

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = kSecond;
	clip.layers.push_back( AnimationLayer{ "base", { channel } } );
	skeleton.clips.push_back( clip );
	return skeleton;
}
} // namespace

TEST( AnimationTests, ACurveHoldsItsEndsAndItsDefaultWithoutKeys )
{
	EXPECT_FLOAT_EQ( MakeCurve( {} ).Sample( 5 ), 7.0f );

	const AnimationCurve curve = MakeCurve( { AnimationKey{ kSecond, 2.0f, AnimationKey::kLinear }, AnimationKey{ 2 * kSecond, 4.0f, AnimationKey::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( 0 ), 2.0f );
	EXPECT_FLOAT_EQ( curve.Sample( 3 * kSecond ), 4.0f );
}

TEST( AnimationTests, LinearKeysAreJoinedByStraightLines )
{
	const AnimationCurve curve = MakeCurve( { AnimationKey{ 0, 2.0f, AnimationKey::kLinear }, AnimationKey{ kSecond, 4.0f, AnimationKey::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond / 4 ), 2.5f );
}

TEST( AnimationTests, ConstantKeysHoldOrJumpToTheNext )
{
	const AnimationCurve held = MakeCurve( { AnimationKey{ 0, 2.0f, AnimationKey::kConstant }, AnimationKey{ kSecond, 4.0f, AnimationKey::kConstant } } );
	EXPECT_FLOAT_EQ( held.Sample( kSecond / 2 ), 2.0f );

	const AnimationCurve next = MakeCurve( { AnimationKey{ 0, 2.0f, AnimationKey::kConstant | AnimationKey::kConstantNext }, AnimationKey{ kSecond, 4.0f, AnimationKey::kConstant } } );
	EXPECT_FLOAT_EQ( next.Sample( kSecond / 2 ), 4.0f );
}

TEST( AnimationTests, CubicKeysFollowTheirStoredSlopes )
{
	// Note: Flat slopes ease in and out, halfway is still halfway but a quarter in is less than a quarter of the way
	const i32            flags = AnimationKey::kCubic | AnimationKey::kTangentUser;
	const AnimationCurve flat  = MakeCurve( { AnimationKey{ 0, 0.0f, flags }, AnimationKey{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( flat.Sample( kSecond / 2 ), 0.5f, 1e-6f );
	EXPECT_NEAR( flat.Sample( kSecond / 4 ), 0.15625f, 1e-6f );

	// Note: A slope of 1 a second leaving and arriving over a one second rise of 1 is a straight line
	const AnimationCurve straight = MakeCurve( { AnimationKey{ 0, 0.0f, flags, { 1.0f, 1.0f, 0.0f, 0.0f } }, AnimationKey{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( straight.Sample( kSecond / 4 ), 0.25f, 1e-6f );
}

TEST( AnimationTests, AutoCubicKeysRunThroughTheirNeighboursAndClampedPeaksDontOvershoot )
{
	// Note: Evenly rising keys make a straight line through the middle key
	const i32            flags  = AnimationKey::kCubic;
	const AnimationCurve rising = MakeCurve( { AnimationKey{ 0, 0.0f, flags }, AnimationKey{ kSecond, 1.0f, flags }, AnimationKey{ 2 * kSecond, 2.0f, flags } } );
	EXPECT_FLOAT_EQ( rising.Sample( kSecond ), 1.0f );
	EXPECT_GT( rising.Sample( kSecond + kSecond / 4 ), 1.0f );

	const i32            clamped = AnimationKey::kCubic | AnimationKey::kTangentClamp;
	const AnimationCurve peak    = MakeCurve( { AnimationKey{ 0, 0.0f, clamped }, AnimationKey{ kSecond, 1.0f, clamped }, AnimationKey{ 2 * kSecond, 0.0f, clamped } } );
	for( i64 time = 0; time <= 2 * kSecond; time += kSecond / 10 )
	{
		EXPECT_LE( peak.Sample( time ), 1.0f + 1e-6f ) << time;
	}
}

TEST( AnimationTests, AChannelTakesItsDefaultWhereAPartHasNoCurve )
{
	AnimationChannel channel;
	channel.defaultValue = Vec3( 1.0f, 2.0f, 3.0f );
	channel.curves[1]    = MakeCurve( { AnimationKey{ 0, 5.0f, AnimationKey::kLinear } } );
	EXPECT_TRUE( IsClose( channel.Sample( 0 ), Vec3( 1.0f, 5.0f, 3.0f ), 1e-6f ) );
}

TEST( AnimationTests, TransformPartsFollowTheFbxFormula )
{
	// Note: Turned a quarter around Z about a pivot at 1, 0, 0, the origin goes round it to 1, -1, then up 2 to 1, 1
	TransformParts parts;
	parts.rotation      = Vec3( 0.0f, 0.0f, 90.0f );
	parts.rotationPivot = Vec3( 1.0f, 0.0f, 0.0f );
	parts.translation   = Vec3( 0.0f, 2.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( parts.ToMatrix44(), Vec3::V_Zero ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );

	// Note: Scaling is about its own pivot
	TransformParts scaled;
	scaled.scaling      = Vec3( 2.0f, 2.0f, 2.0f );
	scaled.scalingPivot = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( scaled.ToMatrix44(), Vec3::V_Zero ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: The pre-rotation turns after the rotation, so a quarter turn around X then pre-rotated around Z
	TransformParts preRotated;
	preRotated.rotation    = Vec3( 90.0f, 0.0f, 0.0f );
	preRotated.preRotation = Vec3( 0.0f, 0.0f, 90.0f );
	EXPECT_TRUE( IsClose( Apply( preRotated.ToMatrix44(), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( AnimationTests, RotationOrdersTurnTheirFirstAxisFirst )
{
	// Note: XYZ turns X first, taking Y to Z, then Y takes Z to X. ZYX turns Z first, by nothing here, then Y, which
	// leaves Y where it is, then X takes it to Z
	const Vec3 degrees( 90.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( TransformParts::MakeEulerRotation( degrees, 0 ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( TransformParts::MakeEulerRotation( degrees, 5 ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( AnimationTests, NodesAtRestSitInsideTheirParents )
{
	ModelSkeleton skeleton = MakeTwoNodes();
	skeleton.fileToModel   = Matrix44( Vec4( 2.0f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 2.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 2.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );

	std::vector<Matrix44> matrices;
	skeleton.EvaluateNodes( nullptr, 0.5, matrices );
	ASSERT_EQ( matrices.size(), 2u );
	EXPECT_TRUE( IsClose( Apply( matrices[1], Vec3::V_Zero ), Vec3( 20.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( AnimationTests, AClipMovesTheNodesItAnimates )
{
	const ModelSkeleton skeleton = MakeTwoNodes();

	std::vector<Matrix44> matrices;
	skeleton.EvaluateNodes( &skeleton.clips[0], 0.5, matrices );
	EXPECT_TRUE( IsClose( Apply( matrices[0], Vec3::V_Zero ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( matrices[1], Vec3::V_Zero ), Vec3( 12.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( AnimationTests, ParentsAreEvaluatedBeforeChildrenWhateverTheirOrder )
{
	// Note: The child first, then its parent
	ModelSkeleton skeleton;
	skeleton.nodes.resize( 2 );
	skeleton.nodes[0].parent             = 1;
	skeleton.nodes[0].restMatrix.col[3]  = Vec4( 0.0f, 1.0f, 0.0f, 1.0f );
	skeleton.nodes[1].restMatrix.col[3]  = Vec4( 5.0f, 0.0f, 0.0f, 1.0f );

	std::vector<Matrix44> matrices;
	skeleton.EvaluateNodes( nullptr, 0.0, matrices );
	EXPECT_TRUE( IsClose( Apply( matrices[0], Vec3::V_Zero ), Vec3( 5.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( AnimationTests, AParentLoopStillEvaluates )
{
	ModelSkeleton skeleton;
	skeleton.nodes.resize( 2 );
	skeleton.nodes[0].parent = 1;
	skeleton.nodes[1].parent = 0;

	std::vector<Matrix44> matrices;
	skeleton.EvaluateNodes( nullptr, 0.0, matrices );
	EXPECT_EQ( matrices.size(), 2u );
}

TEST( AnimationTests, ThePaletteIsEachNodesMatrixTimesItsOffset )
{
	ModelSkeleton skeleton = MakeTwoNodes();
	Matrix44      offset;
	offset.col[3] = Vec4( -12.0f, -1.0f, 0.0f, 1.0f );
	skeleton.palette = { { 1, offset }, { AnimationChannel::kNoNode, offset } };

	std::vector<Matrix44> matrices;
	std::vector<Matrix44> palette;
	skeleton.EvaluateNodes( &skeleton.clips[0], 0.5, matrices );
	skeleton.BuildPalette( matrices, palette );
	ASSERT_EQ( palette.size(), 2u );
	EXPECT_TRUE( IsCloseMatrix( palette[0], Matrix44(), 1e-5f ) );

	// Note: An entry without a node stays where it was built
	EXPECT_TRUE( IsCloseMatrix( palette[1], Matrix44(), 1e-6f ) );
	EXPECT_EQ( skeleton.FindClip( "slide" ), &skeleton.clips[0] );
	EXPECT_EQ( skeleton.FindClip( "walk" ), nullptr );
}

TEST( AnimationTests, EulerAnglesComeBackInEveryRotationOrder )
{
	// Note: Each order's axes, first to last, as FBX numbers them. Compared as matrices, as a quarter turn of the middle
	// axis has many angles for the same rotation
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const float          turns[][3]         = { { 30.0f, -50.0f, 70.0f }, { -120.0f, 10.0f, 160.0f }, { 20.0f, 90.0f, 40.0f }, { 20.0f, -90.0f, 40.0f }, { 0.0f, 0.0f, 0.0f } };
	for( int order = 0; order < 6; ++order )
	{
		for( const auto& turn : turns )
		{
			// Note: The first, middle and last turns go around the order's first, middle and last axes
			float values[3]                   = {};
			values[kAxesByOrder[order][0]] = turn[0];
			values[kAxesByOrder[order][1]] = turn[1];
			values[kAxesByOrder[order][2]] = turn[2];
			const Vec3 angles( values[0], values[1], values[2] );

			const Matrix44 rotation = TransformParts::MakeEulerRotation( angles, order );
			const Vec3     found    = TransformParts::GetEulerDegrees( rotation, order );
			EXPECT_TRUE( IsCloseMatrix( TransformParts::MakeEulerRotation( found, order ), rotation, 1e-4f ) ) << "order " << order << " turns " << turn[0] << ", " << turn[1] << ", " << turn[2];
		}
	}
}
TEST( AnimationTests, PartsSetFromATransformPlaceTheNodeThereAndKeepTheirPivots )
{
	TransformParts parts;
	parts.rotationOrder  = 3;
	parts.preRotation    = Vec3( -90.0f, 0.0f, 0.0f );
	parts.postRotation   = Vec3( 0.0f, 30.0f, 0.0f );
	parts.rotationPivot  = Vec3( 1.0f, 2.0f, 3.0f );
	parts.rotationOffset = Vec3( 0.5f, 0.0f, 0.0f );
	parts.scalingPivot   = Vec3( 0.0f, 1.0f, 0.0f );

	const Transform transform( Vec3( 4.0f, -2.0f, 7.0f ), Transform::FromMatrix44( TransformParts::MakeEulerRotation( Vec3( 10.0f, 20.0f, 30.0f ), 0 ) ).rotation, Vec3( 2.0f, 2.0f, 2.0f ) );
	parts.SetFromTransform( transform );
	EXPECT_TRUE( IsCloseMatrix( parts.ToMatrix44(), transform.ToMatrix44(), 1e-4f ) );
	EXPECT_TRUE( IsClose( parts.preRotation, Vec3( -90.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( parts.rotationPivot, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
}
namespace
{
// Note: Five auto cubic keys a second apart, going up and down
AnimationCurve MakeWave()
{
	const i32 flags = AnimationKey::kCubic | AnimationKey::kTangentAuto;
	return MakeCurve( { AnimationKey{ 0, 0.0f, flags }, AnimationKey{ kSecond, 2.0f, flags }, AnimationKey{ 2 * kSecond, 1.0f, flags }, AnimationKey{ 3 * kSecond, 4.0f, flags },
	                    AnimationKey{ 4 * kSecond, 3.0f, flags } } );
}

std::vector<float> SampleEvery( const AnimationCurve& curve, i64 from, i64 to )
{
	std::vector<float> values;
	for( i64 time = from; time <= to; time += kSecond / 20 )
	{
		values.push_back( curve.Sample( time ) );
	}
	return values;
}
} // namespace

TEST( AnimationTests, KeySlopesAreTheOnesTheCurveFollows )
{
	// Note: Compared with how the curve moves just after and just before the middle key
	const AnimationCurve curve = MakeWave();
	const i64            step  = kSecond / 10000;
	const double         after  = ( curve.Sample( 2 * kSecond + step ) - curve.Sample( 2 * kSecond ) ) / ( static_cast<double>( step ) / kSecond );
	const double         before = ( curve.Sample( 2 * kSecond ) - curve.Sample( 2 * kSecond - step ) ) / ( static_cast<double>( step ) / kSecond );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), after, 1e-2 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), before, 1e-2 );
	EXPECT_EQ( curve.GetLeavingSlope( 9 ), 0.0 );
}

TEST( AnimationTests, SettingAKeysSlopesOnlyChangesTheCurveAroundIt )
{
	AnimationCurve           curve  = MakeWave();
	const std::vector<float> first  = SampleEvery( curve, 0, kSecond );
	const std::vector<float> last   = SampleEvery( curve, 3 * kSecond, 4 * kSecond );
	const std::vector<float> middle = SampleEvery( curve, kSecond, 3 * kSecond );

	curve.SetSlopes( 2, 3.0, -2.0 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), 3.0, 1e-6 );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), -2.0, 1e-6 );
	EXPECT_TRUE( ( curve.keys[2].flags & AnimationKey::kTangentUser ) != 0 );
	const std::vector<float> newFirst = SampleEvery( curve, 0, kSecond );
	const std::vector<float> newLast  = SampleEvery( curve, 3 * kSecond, 4 * kSecond );
	for( u64 i = 0; i < first.size(); ++i )
	{
		EXPECT_NEAR( newFirst[i], first[i], 1e-5f ) << i;
		EXPECT_NEAR( newLast[i], last[i], 1e-5f ) << i;
	}
	EXPECT_NE( SampleEvery( curve, kSecond, 3 * kSecond ), middle );

	// Note: Back to worked out slopes, the key leaves as it did
	curve.SetAutoSlopes( 2 );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), MakeWave().GetLeavingSlope( 2 ), 1e-6 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), MakeWave().GetArrivingSlope( 2 ), 1e-6 );
}

TEST( AnimationTests, InsertingAKeyKeepsTheCurvesShape )
{
	AnimationCurve           curve  = MakeWave();
	const std::vector<float> before = SampleEvery( curve, -kSecond, 5 * kSecond );
	const u64                index  = curve.InsertKey( kSecond + kSecond / 3 );
	EXPECT_EQ( index, 2u );
	ASSERT_EQ( curve.keys.size(), 6u );
	const std::vector<float> after = SampleEvery( curve, -kSecond, 5 * kSecond );
	for( u64 i = 0; i < before.size(); ++i )
	{
		EXPECT_NEAR( after[i], before[i], 1e-3f ) << i;
	}

	// Note: A key already there is returned, and keys before the first and after the last hold the ends
	EXPECT_EQ( curve.InsertKey( kSecond ), 1u );
	EXPECT_EQ( curve.InsertKey( 6 * kSecond ), 6u );
	EXPECT_FLOAT_EQ( curve.keys[6].value, 3.0f );
}

TEST( AnimationTests, InsertingIntoLinearAndConstantSpansKeepsThem )
{
	AnimationCurve linear = MakeCurve( { AnimationKey{ 0, 0.0f, AnimationKey::kLinear }, AnimationKey{ kSecond, 4.0f, AnimationKey::kLinear } } );
	linear.InsertKey( kSecond / 4 );
	EXPECT_FLOAT_EQ( linear.keys[1].value, 1.0f );
	EXPECT_NEAR( linear.Sample( kSecond / 2 ), 2.0f, 1e-5f );

	const i32      next     = AnimationKey::kConstant | AnimationKey::kConstantNext;
	AnimationCurve constant = MakeCurve( { AnimationKey{ 0, 0.0f, next }, AnimationKey{ kSecond, 4.0f, next }, AnimationKey{ 2 * kSecond, 8.0f, next } } );
	constant.InsertKey( kSecond + kSecond / 2 );
	EXPECT_FLOAT_EQ( constant.Sample( kSecond / 2 ), 4.0f );
	EXPECT_TRUE( ( constant.keys[0].flags & AnimationKey::kConstantNext ) != 0 );
}

TEST( AnimationTests, InterpolationCanBeChangedPerKey )
{
	AnimationCurve curve = MakeWave();
	curve.SetInterpolation( 1, AnimationKey::kConstant );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationKey::kConstant );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 2.0f );

	curve.SetInterpolation( 1, AnimationKey::kLinear );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationKey::kLinear );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 1.5f );

	curve.SetInterpolation( 1, AnimationKey::kCubic );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationKey::kCubic );
	EXPECT_NEAR( curve.Sample( kSecond + kSecond / 2 ), MakeWave().Sample( kSecond + kSecond / 2 ), 1e-6f );
}

TEST( AnimationTests, MovedKeysStayBetweenTheirNeighbours )
{
	AnimationCurve curve = MakeWave();
	ASSERT_TRUE( curve.MoveKey( 2, 10 * kSecond, 5.0f ) );
	EXPECT_EQ( curve.keys[2].time, 3 * kSecond - 1 );
	EXPECT_FLOAT_EQ( curve.keys[2].value, 5.0f );
	ASSERT_TRUE( curve.MoveKey( 0, -kSecond, 1.0f ) );
	EXPECT_EQ( curve.keys[0].time, -kSecond );
	EXPECT_FALSE( curve.MoveKey( 7, 0, 0.0f ) );
}