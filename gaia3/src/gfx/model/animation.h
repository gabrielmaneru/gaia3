#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/transform.h>
#include <math/vector.h>

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// Note: One key of an animation curve, its time in FBX ticks and its value. flags and data are FBX's own description of
// how the curve leaves the key, its interpolation and tangents, kept as the file had them
struct AnimationKey
{
	// Note: The parts of flags Sample reads, FBX's values. Constant holds the value until the next key, or jumps to the
	// next key's value with kConstantNext. Cubic follows the slopes: kTangentUser ones stored in data, data[0] leaving
	// this key and data[1] arriving at the next, in value per second, or else ones worked out from the keys around.
	// kTangentClamp keeps a key that is a peak or a dip flat, so the curve doesn't overshoot it. kTangentAuto marks
	// worked out slopes, the same bit as kConstantNext, read by which interpolation the key has. kTangentBreak lets a
	// key's two slopes differ, the curve editor moves them together otherwise
	static constexpr i32 kConstant      = 0x02;
	static constexpr i32 kLinear        = 0x04;
	static constexpr i32 kCubic         = 0x08;
	static constexpr i32 kInterpolation = kConstant | kLinear | kCubic;
	static constexpr i32 kConstantNext  = 0x100;
	static constexpr i32 kTangentAuto   = 0x100;
	static constexpr i32 kTangentTCB    = 0x200;
	static constexpr i32 kTangentUser   = 0x400;
	static constexpr i32 kTangentBreak  = 0x800;
	static constexpr i32 kTangentClamp  = 0x1000 | 0x4000;

	i64                  time  = 0;
	float                value = 0.0f;
	i32                  flags = 0;
	std::array<float, 4> data  = {};

	bool operator==( const AnimationKey& rhs ) const = default;
};

struct AnimationCurve
{
	float                     defaultValue = 0.0f;
	std::vector<AnimationKey> keys;
	i64                       sourceId = 0;

	// Note: The value at time, in ticks. Before the first key it is the first key's value, after the last the last's,
	// and without keys defaultValue. Weighted tangents are read as plain ones
	float Sample( i64 time ) const;

	// Note: The slopes the curve arrives at a key with and leaves it with, in value per second, as Sample uses them for
	// cubic keys: the ones stored, kTangentUser, or else the ones worked out from the keys around. 0 out of range
	double GetArrivingSlope( u64 index ) const;
	double GetLeavingSlope( u64 index ) const;

	// Note: Gives a key its own slopes, FBX's user tangents. The arriving one is stored on the key before, which also
	// becomes a user key keeping the slope it leaves with, and the key keeps the slope the next one arrives with, so
	// the curve only changes around this key
	void SetSlopes( u64 index, double arriving, double leaving );

	// Note: Back to slopes worked out from the keys around, on both sides of the key
	void SetAutoSlopes( u64 index );

	// Note: How the curve leaves the key, kConstant, kLinear or kCubic. A cubic key without its own slopes gets
	// worked out ones
	i32  GetInterpolation( u64 index ) const;
	void SetInterpolation( u64 index, i32 interpolation );

	// Note: Moves a key to time and value, kept between the keys either side so their order stays. False out of range
	bool MoveKey( u64 index, i64 time, float value );

	// Note: Adds a key at time where the curve already is, returning its index, or the key already there. A key in a
	// cubic span takes the curve's slope there, and its neighbours keep theirs, so the curve's shape doesn't change
	u64 InsertKey( i64 time );
};

// Note: One animated value of a node, like its "Lcl Rotation", with a curve for each of its x, y and z that has one.
// defaultValue is its value where a part has no curve
struct AnimationChannel
{
	static constexpr u32 kNoNode = ~0u;

	u32                                          node = kNoNode;
	std::string                                  property;
	Vec3                                         defaultValue = Vec3::V_Zero;
	std::array<std::optional<AnimationCurve>, 3> curves;
	i64                                          sourceId = 0;

	// Note: The x, y and z at time, in ticks
	Vec3 Sample( i64 time ) const;
};

struct AnimationLayer
{
	std::string                   name;
	std::vector<AnimationChannel> channels;
	i64                           sourceId = 0;
};

// Note: One animation of the model, an FBX animation stack, like "fly", playing from start to stop
struct AnimationClip
{
	static constexpr i64 kTicksPerSecond = 46186158000;

	std::string                 name;
	i64                         start = 0;
	i64                         stop  = 0;
	std::vector<AnimationLayer> layers;
	i64                         sourceId = 0;

	double GetLength() const { return static_cast<double>( stop - start ) / static_cast<double>( kTicksPerSecond ); }

	// Note: The tick seconds into the clip lands on
	i64 GetTime( double seconds ) const { return start + static_cast<i64>( seconds * static_cast<double>( kTicksPerSecond ) ); }
};

// Note: A node's place in its parent in the parts FBX keeps it in, which its animation curves change one at a time.
// Angles are in degrees. rotationOrder is FBX's: 0 is XYZ, turning around X first, then XZY, YZX, YXZ, ZXY and ZYX
struct TransformParts
{
	Vec3 translation = Vec3::V_Zero;
	Vec3 rotation    = Vec3::V_Zero;
	Vec3 scaling     = Vec3::V_One;
	int  rotationOrder = 0;

	Vec3 preRotation    = Vec3::V_Zero;
	Vec3 postRotation   = Vec3::V_Zero;
	Vec3 rotationOffset = Vec3::V_Zero;
	Vec3 rotationPivot  = Vec3::V_Zero;
	Vec3 scalingOffset  = Vec3::V_Zero;
	Vec3 scalingPivot   = Vec3::V_Zero;

	// Note: FBX's whole formula: translation, rotation offset and pivot, pre-rotation, rotation, post-rotation, then
	// scaling offset and pivot and scaling. Pre and post rotations always turn in XYZ order
	Matrix44 ToMatrix44() const;

	// Note: Sets translation, rotation and scaling so the parts place the node like transform, keeping the pivots,
	// offsets, pre and post rotations and rotation order. The transform's scale is taken as the scaling
	void SetFromTransform( const Transform& transform );

	// Note: The angles in degrees that MakeEulerRotation turns into rotation, a matrix without scale. Where the middle
	// turn is a quarter, the first angle is 0 and the last takes the whole turn
	static Vec3 GetEulerDegrees( const Matrix44& rotation, int order );

	// Note: Euler angles in degrees turned in an FBX rotation order, XYZ turns around X first, so its matrix is Z * Y * X.
	// The spheric order is read as XYZ
	static Matrix44 MakeEulerRotation( const Vec3& degrees, int order );
};

// Note: What moving an animated model's vertices needs, built with its ModelData, see ModelAsset::BuildModelData. nodes
// are the model's nodes: their parent, their place in it and, for nodes read from FBX, the parts animation changes.
// Each palette entry moves the vertices that name it, along with one node: palette matrix = model matrix of the node
// in the pose * offset. A skin's bones each get an entry, and every drawn node one for its unskinned vertices
struct ModelSkeleton
{
	struct Node
	{
		u32                           parent = AnimationChannel::kNoNode;
		Matrix44                      restMatrix;
		std::optional<TransformParts> parts;
	};

	struct PaletteEntry
	{
		u32      node = AnimationChannel::kNoNode;
		Matrix44 offset;
	};

	std::vector<Node>          nodes;
	Matrix44                   fileToModel;
	std::vector<PaletteEntry>  palette;
	std::vector<AnimationClip> clips;

	// Note: True for a model nothing moves, then it is drawn without a palette
	bool IsEmpty() const { return palette.empty(); }

	// Note: The clip with that name, nullptr when there's none
	const AnimationClip* FindClip( std::string_view name ) const;

	// Note: Where every node is in the model seconds into clip, fileToModel included, like ModelAsset::GetModelMatrix.
	// A null clip gives the rest pose. Channels move only nodes with parts, through their "Lcl Translation",
	// "Lcl Rotation" and "Lcl Scaling". Layers are applied in order, each replacing what the ones before set, they don't
	// blend
	void EvaluateNodes( const AnimationClip* clip, double seconds, std::vector<Matrix44>& outModelMatrices ) const;

	// Note: One matrix per palette entry, from the model matrices EvaluateNodes gives. In the rest pose an unskinned
	// node's entry is identity, its vertices are already where it is
	void BuildPalette( const std::vector<Matrix44>& modelMatrices, std::vector<Matrix44>& outPalette ) const;
};
