#pragma once

#include <core/types.h>

#include <array>
#include <string>
#include <string_view>
#include <vector>

// Note: One value of an FBX node, a number, a string, raw bytes or an array, with the type letter the file stores. Only
// the member its type uses is set. Strings are kept as their bytes, as names like "Body\x00\x01Model" hold a separator
struct FbxProperty
{
	enum class Type : char
	{
		Int16       = 'Y',
		Bool        = 'C',
		Int32       = 'I',
		Float       = 'F',
		Double      = 'D',
		Int64       = 'L',
		String      = 'S',
		Raw         = 'R',
		FloatArray  = 'f',
		DoubleArray = 'd',
		Int64Array  = 'l',
		Int32Array  = 'i',
		BoolArray   = 'b'
	};

	Type type = Type::Int32;

	// Note: Int16, Bool, Int32 and Int64 values
	i64 integer = 0;

	// Note: Float and Double values
	double number = 0.0;

	// Note: String and Raw bytes
	std::string bytes;

	std::vector<float>  floats;
	std::vector<double> doubles;
	std::vector<i64>    int64s;
	std::vector<i32>    int32s;
	std::vector<u8>     bools;

	// Note: Arrays are compressed with zlib in the file when this is set, files keep it as they were read
	bool bCompressed = false;

	static FbxProperty MakeInt32( i32 value );
	static FbxProperty MakeInt64( i64 value );
	static FbxProperty MakeDouble( double value );
	static FbxProperty MakeString( std::string_view value );

	bool IsArray() const;

	// Note: How many values an array holds, 0 for anything else
	u64 GetArrayLength() const;

	bool operator==( const FbxProperty& rhs ) const = default;
};

// Note: A node of an FBX file: a name, its values and the nodes inside it, like "Vertices" with one double array, or
// "Model" with an id, a name and a class, and its Properties70 node inside. A node with children always ends with an
// empty record, bEndsWithNullRecord keeps whether one without children had it too, as some do, so writing gives the
// same structure back
struct FbxNode
{
	std::string              name;
	std::vector<FbxProperty> properties;
	std::vector<FbxNode>     children;
	bool                     bEndsWithNullRecord = false;

	// Note: The first child with that name, nullptr when there is none
	const FbxNode* FindChild( std::string_view childName ) const;
	FbxNode*       FindChild( std::string_view childName );

	bool operator==( const FbxNode& rhs ) const = default;
};

// Note: An FBX file as it is stored, without interpreting it: the version and the tree of nodes, every value kept with
// its type, so writing it back gives the same file. Reads binary files of version 7.4 and the 64-bit 7.5 and later,
// and writes them the same way. Arrays are inflated on reading and compressed again on writing when they were. Writes
// the text form too, for reading and comparing. What the nodes mean, models, geometry, animation, is FbxFile's job
class FbxDocument
{
public:
	// Note: 7400 is FBX 7.4, 7500 and later use 64-bit offsets
	u32                  version = 7400;
	std::vector<FbxNode> nodes;

	// Note: The 16 bytes after the nodes, which the FBX SDK makes from the file's id. Kept, as they are read back
	std::array<u8, 16> footerCode = {};

	// Note: The first top-level node with that name, nullptr when there is none
	const FbxNode* FindNode( std::string_view nodeName ) const;
	FbxNode*       FindNode( std::string_view nodeName );

	// Note: Fails with an error naming what is wrong and where, keeping outDocument empty. Text FBX files are refused,
	// only binary ones are read for now
	static bool Read( std::string_view path, FbxDocument& outDocument );
	static bool ReadBytes( const std::vector<u8>& bytes, FbxDocument& outDocument, std::string_view source = "memory" );

	bool              Write( std::string_view path ) const;
	std::vector<u8>   WriteBytes() const;
	bool              WriteText( std::string_view path ) const;
	std::string       ToText() const;

	bool operator==( const FbxDocument& rhs ) const = default;
};
