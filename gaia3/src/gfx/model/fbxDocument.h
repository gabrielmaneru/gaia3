#pragma once

#include <core/types.h>

#include <array>
#include <string>
#include <string_view>
#include <vector>

// Note: Strings are kept as bytes, names like "Body\x00\x01Model" hold a separator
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

	i64 integer = 0;

	double number = 0.0;

	std::string bytes;

	std::vector<float>  floats;
	std::vector<double> doubles;
	std::vector<i64>    int64s;
	std::vector<i32>    int32s;
	std::vector<u8>     bools;

	bool bCompressed = false;

	static FbxProperty MakeInt32( i32 value );
	static FbxProperty MakeInt64( i64 value );
	static FbxProperty MakeDouble( double value );
	static FbxProperty MakeString( std::string_view value );

	bool IsArray() const;

	u64 GetArrayLength() const;

	bool operator==( const FbxProperty& rhs ) const = default;
};

// Note: bEndsWithNullRecord keeps whether a node without children ended with an empty record, as some do
struct FbxNode
{
	std::string              name;
	std::vector<FbxProperty> properties;
	std::vector<FbxNode>     children;
	bool                     bEndsWithNullRecord = false;

	const FbxNode* FindChild( std::string_view childName ) const;
	FbxNode*       FindChild( std::string_view childName );

	bool operator==( const FbxNode& rhs ) const = default;
};

// A binary FBX file as it is stored, without interpreting it. The file starts with "Kaydara FBX Binary  ", a zero,
// 0x1A 0x00 and the version. Then come node records: the offset where the record ends, the number of values and
// their byte length, the name, the values, then the child records closed by an empty record (13 zero bytes, or 25
// from 7.5 on, where offsets and counts are 64-bit). Each value starts with a type letter: Y C I L F D for int16,
// bool, int32, int64, float and double, S and R for strings and raw bytes with their length, and f d l i b for
// arrays, which hold a count, an encoding (1 for zlib) and their byte length. The top-level list also ends with an
// empty record, then a footer. What the nodes mean, models, geometry and animation, is FbxFile's job
class FbxDocument
{
public:
	// Note: 7400 is FBX 7.4
	u32                  version = 7400;
	std::vector<FbxNode> nodes;

	// Note: Made by the FBX SDK from the file's id, kept as read
	std::array<u8, 16> footerCode = {};

	const FbxNode* FindNode( std::string_view nodeName ) const;
	FbxNode*       FindNode( std::string_view nodeName );

	// Todo: Text FBX files are refused, only binary ones are read
	static bool Read( std::string_view path, FbxDocument& outDocument );
	static bool ReadBytes( const std::vector<u8>& bytes, FbxDocument& outDocument, std::string_view source = "memory" );

	bool            Write( std::string_view path ) const;
	std::vector<u8> WriteBytes() const;
	bool            WriteText( std::string_view path ) const;
	std::string     ToText() const;

	bool operator==( const FbxDocument& rhs ) const = default;
};
