#include "testHelpers.h"

#include <gfx/model/fbxDocument.h>

#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
FbxProperty MakeArray( FbxProperty::Type type, u64 count, bool bCompressed )
{
	FbxProperty property;
	property.type        = type;
	property.bCompressed = bCompressed;
	for( u64 i = 0; i < count; ++i )
	{
		switch( type )
		{
		case FbxProperty::Type::FloatArray:
			property.floats.push_back( static_cast<float>( i ) * 0.5f );
			break;
		case FbxProperty::Type::DoubleArray:
			property.doubles.push_back( static_cast<double>( i ) / 3.0 );
			break;
		case FbxProperty::Type::Int64Array:
			property.int64s.push_back( -static_cast<i64>( i ) * 1000000000000ll );
			break;
		case FbxProperty::Type::Int32Array:
			property.int32s.push_back( static_cast<i32>( i ) - 2 );
			break;
		default:
			property.bools.push_back( static_cast<u8>( i % 2 ) );
			break;
		}
	}
	return property;
}

FbxProperty MakeValue( FbxProperty::Type type, i64 integer, double number = 0.0 )
{
	FbxProperty property;
	property.type    = type;
	property.integer = integer;
	property.number  = number;
	return property;
}

// Note: A small file with a value of every type, arrays compressed and not, a node closed by an empty record without
// children, and a model's name with the separator FBX puts between a name and its class
FbxDocument MakeEveryType( u32 version )
{
	FbxDocument document;
	document.version    = version;
	document.footerCode = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };

	FbxNode header;
	header.name       = "FBXHeaderExtension";
	FbxNode headerVersion;
	headerVersion.name       = "FBXHeaderVersion";
	headerVersion.properties = { FbxProperty::MakeInt32( 1003 ) };
	header.children.push_back( headerVersion );

	FbxNode values;
	values.name       = "Values";
	values.properties = { MakeValue( FbxProperty::Type::Int16, -12 ), MakeValue( FbxProperty::Type::Bool, 1 ), FbxProperty::MakeInt32( -70000 ),
		                  FbxProperty::MakeInt64( 1234567890123ll ), MakeValue( FbxProperty::Type::Float, 0, 0.25 ), FbxProperty::MakeDouble( 1.0 / 3.0 ),
		                  FbxProperty::MakeString( std::string( "Body\x00\x01Model", 11 ) ) };
	FbxProperty raw;
	raw.type  = FbxProperty::Type::Raw;
	raw.bytes = std::string( "\x00\xff\x10", 3 );
	values.properties.push_back( raw );

	FbxNode arrays;
	arrays.name = "Arrays";
	for( const FbxProperty::Type type : { FbxProperty::Type::FloatArray, FbxProperty::Type::DoubleArray, FbxProperty::Type::Int64Array, FbxProperty::Type::Int32Array, FbxProperty::Type::BoolArray } )
	{
		FbxNode plain;
		plain.name       = "Plain";
		plain.properties = { MakeArray( type, 7, false ) };
		FbxNode packed;
		packed.name       = "Packed";
		packed.properties = { MakeArray( type, 300, true ) };
		arrays.children.push_back( plain );
		arrays.children.push_back( packed );
	}

	FbxNode emptyList;
	emptyList.name                = "AnimationStack";
	emptyList.properties          = { FbxProperty::MakeInt64( 42 ) };
	emptyList.bEndsWithNullRecord = true;

	FbxNode objects;
	objects.name     = "Objects";
	objects.children = { values, arrays, emptyList };

	document.nodes = { header, objects };
	return document;
}

FbxDocument RoundTrip( const FbxDocument& document )
{
	FbxDocument loaded;
	EXPECT_TRUE( FbxDocument::ReadBytes( document.WriteBytes(), loaded ) );
	return loaded;
}

u32 ReadU32( const std::vector<u8>& bytes, u64 at )
{
	u32 value = 0;
	std::memcpy( &value, bytes.data() + at, sizeof( value ) );
	return value;
}
} // namespace

TEST( FbxDocumentTests, EveryValueComesBackTheSame )
{
	const FbxDocument document = MakeEveryType( 7400 );
	const FbxDocument loaded   = RoundTrip( document );

	EXPECT_TRUE( loaded == document );
	ASSERT_EQ( loaded.nodes.size(), 2u );
	const FbxNode* values = loaded.nodes[1].FindChild( "Values" );
	ASSERT_NE( values, nullptr );
	EXPECT_EQ( values->properties[3].integer, 1234567890123ll );
	EXPECT_EQ( values->properties[6].bytes, std::string( "Body\x00\x01Model", 11 ) );
}

TEST( FbxDocumentTests, LongOffsetFilesComeBackTheSame )
{
	// Note: 7.5 and later store offsets and counts in 64 bits
	const FbxDocument document = MakeEveryType( 7700 );
	EXPECT_TRUE( RoundTrip( document ) == document );
	EXPECT_GT( document.WriteBytes().size(), MakeEveryType( 7400 ).WriteBytes().size() );
}

TEST( FbxDocumentTests, TheFileStartsAndEndsLikeTheFbxSdkWritesIt )
{
	const std::vector<u8> bytes = MakeEveryType( 7400 ).WriteBytes();

	ASSERT_GT( bytes.size(), 200u );
	EXPECT_EQ( std::memcmp( bytes.data(), "Kaydara FBX Binary  \0\x1a\0", 23 ), 0 );
	EXPECT_EQ( ReadU32( bytes, 23 ), 7400u );

	// Note: The version again 136 bytes before the end, then 120 zeros and the magic end
	EXPECT_EQ( ReadU32( bytes, bytes.size() - 140 ), 7400u );
	EXPECT_EQ( bytes[bytes.size() - 16], 0xf8 );
	EXPECT_EQ( bytes.back(), 0x0b );
}

TEST( FbxDocumentTests, CompressedArraysAreSmaller )
{
	FbxDocument document;
	FbxNode     node;
	node.name = "Zeros";
	FbxProperty zeros;
	zeros.type = FbxProperty::Type::DoubleArray;
	zeros.doubles.assign( 4000, 0.0 );
	node.properties = { zeros };
	document.nodes  = { node };

	const u64 plainSize                            = document.WriteBytes().size();
	document.nodes[0].properties[0].bCompressed = true;
	const u64 packedSize                           = document.WriteBytes().size();

	EXPECT_GT( plainSize, 32000u );
	EXPECT_LT( packedSize, 2000u );
	EXPECT_TRUE( RoundTrip( document ) == document );
}

TEST( FbxDocumentTests, AnEmptyListIsOnlyWrittenWhenTheFileHadOne )
{
	FbxDocument document;
	FbxNode     node;
	node.name      = "Leaf";
	document.nodes = { node };
	const u64 without = document.WriteBytes().size();

	document.nodes[0].bEndsWithNullRecord = true;
	const u64 with                        = document.WriteBytes().size();

	// Note: The empty record adds 13 bytes, padding before the footer can take up to 16 of them back
	EXPECT_NE( with, without );
	EXPECT_TRUE( RoundTrip( document ).nodes[0].bEndsWithNullRecord );
}

TEST( FbxDocumentTests, BrokenFilesFailWithoutAPartialDocument )
{
	const std::vector<u8> bytes = MakeEveryType( 7400 ).WriteBytes();

	// Note: Cut inside the header, inside a node, and inside the arrays
	for( const u64 size : { u64( 10 ), u64( 40 ), bytes.size() / 2 } )
	{
		FbxDocument document;
		document.nodes.emplace_back();
		const std::vector<u8> cut( bytes.begin(), bytes.begin() + static_cast<i64>( size ) );
		EXPECT_FALSE( FbxDocument::ReadBytes( cut, document ) ) << size;
		EXPECT_TRUE( document.nodes.empty() ) << size;
	}

	std::vector<u8> wrongMagic = bytes;
	wrongMagic[0]              = 'X';
	FbxDocument document;
	EXPECT_FALSE( FbxDocument::ReadBytes( wrongMagic, document ) );

	const std::string     text = "; FBX 7.4.0 project file\n";
	const std::vector<u8> textBytes( text.begin(), text.end() );
	EXPECT_FALSE( FbxDocument::ReadBytes( textBytes, document ) );

	EXPECT_FALSE( FbxDocument::Read( "this/file/does/not/exist.fbx", document ) );
}

TEST( FbxDocumentTests, WritingAndReadingAFile )
{
	ScopedTempDir     directory;
	const std::string path     = directory.PathTo( "saved.fbx" );
	const FbxDocument document = MakeEveryType( 7400 );
	ASSERT_TRUE( document.Write( path ) );

	FbxDocument loaded;
	ASSERT_TRUE( FbxDocument::Read( path, loaded ) );
	EXPECT_TRUE( loaded == document );
}

TEST( FbxDocumentTests, TheTextFormReadsLikeATextFbxFile )
{
	FbxDocument document;
	FbxNode     model;
	model.name       = "Model";
	model.properties = { FbxProperty::MakeInt64( 7 ), FbxProperty::MakeString( std::string( "Body\x00\x01Model", 11 ) ), FbxProperty::MakeString( "Mesh" ) };
	FbxNode vertices;
	vertices.name = "Vertices";
	FbxProperty values;
	values.type    = FbxProperty::Type::DoubleArray;
	values.doubles = { 0.5, -1.0, 2.0 };
	vertices.properties = { values };
	FbxNode shading;
	shading.name       = "Shading";
	shading.properties = { MakeValue( FbxProperty::Type::Bool, 1 ) };
	model.children     = { vertices, shading };
	document.nodes     = { model };

	EXPECT_EQ( document.ToText(), "; FBX 7.4.0 project file\n"
	                              "; Written by gaia3 for reading and comparing\n"
	                              "; ----------------------------------------------------\n"
	                              "\n"
	                              "Model: 7, \"Model::Body\", \"Mesh\" {\n"
	                              "\tVertices: *3 {\n"
	                              "\t\ta: 0.5,-1,2\n"
	                              "\t}\n"
	                              "\tShading: T\n"
	                              "}\n" );
}

TEST( FbxDocumentTests, ThePhoenixComesBackTheSame )
{
	// Note: The sample's FBX, written by the FBX SDK from 3ds Max. The sample assets aren't in the repository, so this
	// only runs where the file is
	const std::string path = std::string( GAIA3_SAMPLE_ASSETS_PATH ) + "phoenix-bird/source/fly.fbx";
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	FbxDocument document;
	ASSERT_TRUE( FbxDocument::Read( path, document ) );
	EXPECT_EQ( document.version, 7400u );
	for( const char* name : { "FBXHeaderExtension", "GlobalSettings", "Definitions", "Objects", "Connections", "Takes" } )
	{
		EXPECT_NE( document.FindNode( name ), nullptr ) << name;
	}

	// Note: Its one geometry has whole positions, three numbers each, in a compressed array
	const FbxNode* geometry = document.FindNode( "Objects" )->FindChild( "Geometry" );
	ASSERT_NE( geometry, nullptr );
	const FbxNode* vertices = geometry->FindChild( "Vertices" );
	ASSERT_NE( vertices, nullptr );
	ASSERT_EQ( vertices->properties.size(), 1u );
	EXPECT_EQ( vertices->properties[0].type, FbxProperty::Type::DoubleArray );
	EXPECT_GT( vertices->properties[0].doubles.size(), 0u );
	EXPECT_EQ( vertices->properties[0].doubles.size() % 3, 0u );
	EXPECT_TRUE( vertices->properties[0].bCompressed );

	EXPECT_TRUE( RoundTrip( document ) == document );
}
