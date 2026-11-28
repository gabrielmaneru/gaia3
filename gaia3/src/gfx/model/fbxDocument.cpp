#include "fbxDocument.h"

#include <core/log.h>

#include <stb_image.h>

// Note: The engine only needs stb_image_write's zlib compressor, for arrays the file had compressed
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include <stb_image_write.h>

#include <charconv>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>

namespace
{
// Note: The start of every binary FBX file: 20 characters and a zero, then two bytes, then the version
constexpr char kBinaryMagic[]   = "Kaydara FBX Binary  ";
constexpr u64  kMagicSize       = 21;
constexpr u64  kHeaderSize      = 27;
constexpr u32  kLongOffsetsFrom = 7500;

// Note: The end of every binary FBX file, the same in all of them
constexpr std::array<u8, 16> kFooterMagic = { 0xf8, 0x5a, 0x8c, 0x6a, 0xde, 0xf5, 0xd9, 0x7e, 0xec, 0xe9, 0x0c, 0xe3, 0x75, 0x8f, 0x29, 0x0b };

// Note: Deep enough for any real file, a broken one can't recurse forever
constexpr int kMaxDepth = 64;

// Note: How many bytes one value of an array takes
u64 GetElementSize( FbxProperty::Type type )
{
	switch( type )
	{
	case FbxProperty::Type::DoubleArray:
	case FbxProperty::Type::Int64Array:
		return 8;
	case FbxProperty::Type::BoolArray:
		return 1;
	default:
		return 4;
	}
}

// Note: Reads the bytes of a file in order, failing instead of reading past the end
struct ByteReader
{
	const std::vector<u8>& bytes;
	u64                    offset = 0;

	u64 GetRemaining() const { return bytes.size() - offset; }

	bool ReadBytes( void* outData, u64 size )
	{
		if( size > GetRemaining() )
			return false;

		std::memcpy( outData, bytes.data() + offset, size );
		offset += size;
		return true;
	}

	template <typename T>
	bool Read( T& outValue )
	{
		return ReadBytes( &outValue, sizeof( T ) );
	}

	// Note: Offsets and counts are 32-bit before 7.5 and 64-bit after
	bool ReadSize( bool bLong, u64& outValue )
	{
		if( bLong )
			return Read( outValue );

		u32 value = 0;
		if( !Read( value ) )
			return false;

		outValue = value;
		return true;
	}
};

// Note: Copies the array's raw values into the member its type uses
void SetArrayValues( FbxProperty& property, const u8* data, u64 count )
{
	switch( property.type )
	{
	case FbxProperty::Type::FloatArray:
		property.floats.resize( count );
		std::memcpy( property.floats.data(), data, count * sizeof( float ) );
		break;
	case FbxProperty::Type::DoubleArray:
		property.doubles.resize( count );
		std::memcpy( property.doubles.data(), data, count * sizeof( double ) );
		break;
	case FbxProperty::Type::Int64Array:
		property.int64s.resize( count );
		std::memcpy( property.int64s.data(), data, count * sizeof( i64 ) );
		break;
	case FbxProperty::Type::Int32Array:
		property.int32s.resize( count );
		std::memcpy( property.int32s.data(), data, count * sizeof( i32 ) );
		break;
	default:
		property.bools.assign( data, data + count );
		break;
	}
}

// Note: The array's values as the file stores them, before any compression
std::vector<u8> GetArrayBytes( const FbxProperty& property )
{
	const u8* data = nullptr;
	switch( property.type )
	{
	case FbxProperty::Type::FloatArray:
		data = reinterpret_cast<const u8*>( property.floats.data() );
		break;
	case FbxProperty::Type::DoubleArray:
		data = reinterpret_cast<const u8*>( property.doubles.data() );
		break;
	case FbxProperty::Type::Int64Array:
		data = reinterpret_cast<const u8*>( property.int64s.data() );
		break;
	case FbxProperty::Type::Int32Array:
		data = reinterpret_cast<const u8*>( property.int32s.data() );
		break;
	default:
		data = property.bools.data();
		break;
	}
	const u64 size = property.GetArrayLength() * GetElementSize( property.type );
	return std::vector<u8>( data, data + size );
}

bool ReadProperty( ByteReader& reader, FbxProperty& outProperty, std::string& outError )
{
	char typeCode = 0;
	if( !reader.Read( typeCode ) )
	{
		outError = "a property's type is cut off";
		return false;
	}

	outProperty.type = static_cast<FbxProperty::Type>( typeCode );
	switch( outProperty.type )
	{
	case FbxProperty::Type::Int16:
	{
		i16 value = 0;
		if( !reader.Read( value ) )
			break;
		outProperty.integer = value;
		return true;
	}
	case FbxProperty::Type::Bool:
	{
		u8 value = 0;
		if( !reader.Read( value ) )
			break;
		outProperty.integer = value;
		return true;
	}
	case FbxProperty::Type::Int32:
	{
		i32 value = 0;
		if( !reader.Read( value ) )
			break;
		outProperty.integer = value;
		return true;
	}
	case FbxProperty::Type::Int64:
		if( !reader.Read( outProperty.integer ) )
			break;
		return true;
	case FbxProperty::Type::Float:
	{
		float value = 0.0f;
		if( !reader.Read( value ) )
			break;
		outProperty.number = value;
		return true;
	}
	case FbxProperty::Type::Double:
		if( !reader.Read( outProperty.number ) )
			break;
		return true;
	case FbxProperty::Type::String:
	case FbxProperty::Type::Raw:
	{
		u32 length = 0;
		if( !reader.Read( length ) || length > reader.GetRemaining() )
			break;
		outProperty.bytes.assign( reinterpret_cast<const char*>( reader.bytes.data() + reader.offset ), length );
		reader.offset += length;
		return true;
	}
	case FbxProperty::Type::FloatArray:
	case FbxProperty::Type::DoubleArray:
	case FbxProperty::Type::Int64Array:
	case FbxProperty::Type::Int32Array:
	case FbxProperty::Type::BoolArray:
	{
		u32 count          = 0;
		u32 encoding       = 0;
		u32 compressedSize = 0;
		if( !reader.Read( count ) || !reader.Read( encoding ) || !reader.Read( compressedSize ) || compressedSize > reader.GetRemaining() )
			break;

		const u64 size = static_cast<u64>( count ) * GetElementSize( outProperty.type );
		const u8* data = reader.bytes.data() + reader.offset;
		reader.offset += compressedSize;
		if( encoding == 0 )
		{
			if( compressedSize != size )
			{
				outError = "an array's size doesn't match its length";
				return false;
			}
			SetArrayValues( outProperty, data, count );
			return true;
		}

		if( encoding != 1 )
		{
			outError = "an array has an unknown encoding " + std::to_string( encoding );
			return false;
		}

		// Note: zlib, with its header, inflated to exactly the array's size
		std::vector<u8> inflated( size );
		const int       inflatedSize = stbi_zlib_decode_buffer( reinterpret_cast<char*>( inflated.data() ), static_cast<int>( size ), reinterpret_cast<const char*>( data ), static_cast<int>( compressedSize ) );
		if( inflatedSize != static_cast<int>( size ) )
		{
			outError = "a compressed array doesn't inflate to its length";
			return false;
		}
		SetArrayValues( outProperty, inflated.data(), count );
		outProperty.bCompressed = true;
		return true;
	}
	default:
		outError = std::string( "a property has an unknown type '" ) + typeCode + "'";
		return false;
	}

	outError = "a property is cut off";
	return false;
}

// Note: One node record and everything inside it. A record of zeros ends a list of nodes, outIsNull tells the caller
bool ReadNode( ByteReader& reader, bool bLong, int depth, FbxNode& outNode, bool& outIsNull, std::string& outError )
{
	const u64 start        = reader.offset;
	u64       endOffset    = 0;
	u64       count        = 0;
	u64       propertySize = 0;
	u8        nameLength   = 0;
	if( !reader.ReadSize( bLong, endOffset ) || !reader.ReadSize( bLong, count ) || !reader.ReadSize( bLong, propertySize ) || !reader.Read( nameLength ) )
	{
		outError = "a node is cut off at byte " + std::to_string( start );
		return false;
	}

	outIsNull = endOffset == 0 && count == 0 && propertySize == 0 && nameLength == 0;
	if( outIsNull )
		return true;

	if( endOffset > reader.bytes.size() || endOffset <= start || nameLength > reader.GetRemaining() )
	{
		outError = "a node at byte " + std::to_string( start ) + " ends outside the file";
		return false;
	}
	if( depth > kMaxDepth )
	{
		outError = "nodes are nested too deeply at byte " + std::to_string( start );
		return false;
	}

	outNode.name.assign( reinterpret_cast<const char*>( reader.bytes.data() + reader.offset ), nameLength );
	reader.offset += nameLength;

	const u64 propertiesStart = reader.offset;
	outNode.properties.resize( count );
	for( FbxProperty& property : outNode.properties )
	{
		if( !ReadProperty( reader, property, outError ) )
		{
			outError = "node " + outNode.name + " at byte " + std::to_string( start ) + ": " + outError;
			return false;
		}
	}
	if( reader.offset != propertiesStart + propertySize )
	{
		outError = "node " + outNode.name + " at byte " + std::to_string( start ) + " has the wrong size for its properties";
		return false;
	}

	// Note: Whatever is left before the node's end is its list of children, closed by a record of zeros. Only a node
	// without children needs to remember it, one with children always has it
	if( reader.offset < endOffset )
	{
		while( true )
		{
			FbxNode child;
			bool    bChildIsNull = false;
			if( !ReadNode( reader, bLong, depth + 1, child, bChildIsNull, outError ) )
				return false;
			if( bChildIsNull )
				break;
			outNode.children.push_back( std::move( child ) );
		}
		outNode.bEndsWithNullRecord = outNode.children.empty();
	}

	if( reader.offset != endOffset )
	{
		outError = "node " + outNode.name + " at byte " + std::to_string( start ) + " doesn't end where it says";
		return false;
	}
	return true;
}

// Note: Writes the bytes of a file in order, offsets are patched in once their node is written
struct ByteWriter
{
	std::vector<u8> bytes;

	void WriteBytes( const void* data, u64 size )
	{
		const u8* begin = static_cast<const u8*>( data );
		bytes.insert( bytes.end(), begin, begin + size );
	}

	template <typename T>
	void Write( const T& value )
	{
		WriteBytes( &value, sizeof( T ) );
	}

	void WriteSize( bool bLong, u64 value )
	{
		if( bLong )
		{
			Write( value );
		}
		else
		{
			Write( static_cast<u32>( value ) );
		}
	}

	void PatchSize( bool bLong, u64 at, u64 value )
	{
		if( bLong )
		{
			std::memcpy( bytes.data() + at, &value, sizeof( value ) );
		}
		else
		{
			const u32 shortValue = static_cast<u32>( value );
			std::memcpy( bytes.data() + at, &shortValue, sizeof( shortValue ) );
		}
	}

	void WriteNullRecord( bool bLong ) { bytes.insert( bytes.end(), bLong ? 25 : 13, 0 ); }
};

void WriteProperty( ByteWriter& writer, const FbxProperty& property )
{
	writer.Write( static_cast<char>( property.type ) );
	switch( property.type )
	{
	case FbxProperty::Type::Int16:
		writer.Write( static_cast<i16>( property.integer ) );
		break;
	case FbxProperty::Type::Bool:
		writer.Write( static_cast<u8>( property.integer ) );
		break;
	case FbxProperty::Type::Int32:
		writer.Write( static_cast<i32>( property.integer ) );
		break;
	case FbxProperty::Type::Int64:
		writer.Write( property.integer );
		break;
	case FbxProperty::Type::Float:
		writer.Write( static_cast<float>( property.number ) );
		break;
	case FbxProperty::Type::Double:
		writer.Write( property.number );
		break;
	case FbxProperty::Type::String:
	case FbxProperty::Type::Raw:
		writer.Write( static_cast<u32>( property.bytes.size() ) );
		writer.WriteBytes( property.bytes.data(), property.bytes.size() );
		break;
	default:
	{
		std::vector<u8> data = GetArrayBytes( property );
		writer.Write( static_cast<u32>( property.GetArrayLength() ) );
		if( property.bCompressed )
		{
			int  compressedSize = 0;
			u8*  compressed     = stbi_zlib_compress( data.data(), static_cast<int>( data.size() ), &compressedSize, 8 );
			writer.Write( static_cast<u32>( 1 ) );
			writer.Write( static_cast<u32>( compressedSize ) );
			writer.WriteBytes( compressed, static_cast<u64>( compressedSize ) );
			std::free( compressed );
		}
		else
		{
			writer.Write( static_cast<u32>( 0 ) );
			writer.Write( static_cast<u32>( data.size() ) );
			writer.WriteBytes( data.data(), data.size() );
		}
		break;
	}
	}
}

void WriteNode( ByteWriter& writer, bool bLong, const FbxNode& node )
{
	// Note: The end offset and the size of the properties are only known once they are written
	const u64 start = writer.bytes.size();
	writer.WriteSize( bLong, 0 );
	writer.WriteSize( bLong, node.properties.size() );
	const u64 propertySizeAt = writer.bytes.size();
	writer.WriteSize( bLong, 0 );
	writer.Write( static_cast<u8>( node.name.size() ) );
	writer.WriteBytes( node.name.data(), node.name.size() );

	const u64 propertiesStart = writer.bytes.size();
	for( const FbxProperty& property : node.properties )
	{
		WriteProperty( writer, property );
	}
	writer.PatchSize( bLong, propertySizeAt, writer.bytes.size() - propertiesStart );

	if( !node.children.empty() || node.bEndsWithNullRecord )
	{
		for( const FbxNode& child : node.children )
		{
			WriteNode( writer, bLong, child );
		}
		writer.WriteNullRecord( bLong );
	}
	writer.PatchSize( bLong, start, writer.bytes.size() );
}

// Note: The shortest text that reads back as exactly the same number
template <typename T>
void AppendNumber( std::string& text, T value )
{
	char buffer[32];
	const auto [end, errorCode] = std::to_chars( buffer, buffer + sizeof( buffer ), value );
	text.append( buffer, errorCode == std::errc() ? end : buffer );
}

std::string ToBase64( const std::string& bytes )
{
	static constexpr char kDigits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::string           text;
	for( u64 i = 0; i < bytes.size(); i += 3 )
	{
		const u32 a     = static_cast<u8>( bytes[i] );
		const u32 b     = i + 1 < bytes.size() ? static_cast<u8>( bytes[i + 1] ) : 0;
		const u32 c     = i + 2 < bytes.size() ? static_cast<u8>( bytes[i + 2] ) : 0;
		const u32 group = ( a << 16 ) | ( b << 8 ) | c;
		text += kDigits[( group >> 18 ) & 63];
		text += kDigits[( group >> 12 ) & 63];
		text += i + 1 < bytes.size() ? kDigits[( group >> 6 ) & 63] : '=';
		text += i + 2 < bytes.size() ? kDigits[group & 63] : '=';
	}
	return text;
}

// Note: Strings are quoted as text FBX writes them: "Name\x00\x01Class" becomes "Class::Name", quotes become &quot;
std::string QuoteString( const std::string& value )
{
	std::string    shown     = value;
	const u64      separator = value.find( std::string( "\x00\x01", 2 ) );
	if( separator != std::string::npos )
	{
		shown = value.substr( separator + 2 ) + "::" + value.substr( 0, separator );
	}

	std::string quoted = "\"";
	for( const char character : shown )
	{
		quoted += character == '"' ? std::string( "&quot;" ) : std::string( 1, character );
	}
	return quoted + "\"";
}

void AppendValue( std::string& text, const FbxProperty& property )
{
	switch( property.type )
	{
	case FbxProperty::Type::Bool:
		text += property.integer != 0 ? "T" : "F";
		break;
	case FbxProperty::Type::Int16:
	case FbxProperty::Type::Int32:
	case FbxProperty::Type::Int64:
		text += std::to_string( property.integer );
		break;
	case FbxProperty::Type::Float:
		AppendNumber( text, static_cast<float>( property.number ) );
		break;
	case FbxProperty::Type::Double:
		AppendNumber( text, property.number );
		break;
	case FbxProperty::Type::String:
		text += QuoteString( property.bytes );
		break;
	case FbxProperty::Type::Raw:
		text += "\"" + ToBase64( property.bytes ) + "\"";
		break;
	default:
		break;
	}
}

void AppendArrayValues( std::string& text, const FbxProperty& property )
{
	for( u64 i = 0; i < property.GetArrayLength(); ++i )
	{
		if( i > 0 )
		{
			text += ',';
		}

		switch( property.type )
		{
		case FbxProperty::Type::FloatArray:
			AppendNumber( text, property.floats[i] );
			break;
		case FbxProperty::Type::DoubleArray:
			AppendNumber( text, property.doubles[i] );
			break;
		case FbxProperty::Type::Int64Array:
			text += std::to_string( property.int64s[i] );
			break;
		case FbxProperty::Type::Int32Array:
			text += std::to_string( property.int32s[i] );
			break;
		default:
			text += property.bools[i] != 0 ? '1' : '0';
			break;
		}
	}
}

void AppendNodeText( std::string& text, const FbxNode& node, int depth )
{
	const std::string indent( depth, '\t' );
	text += indent + node.name + ":";

	// Note: Single values on the node's line, an array opens a block holding its values as an "a:" line
	const FbxProperty* array  = nullptr;
	bool               bFirst = true;
	for( const FbxProperty& property : node.properties )
	{
		if( property.IsArray() )
		{
			array = &property;
			continue;
		}
		text += bFirst ? " " : ", ";
		AppendValue( text, property );
		bFirst = false;
	}

	const bool bBlock = array != nullptr || !node.children.empty() || node.bEndsWithNullRecord;
	if( !bBlock )
	{
		text += '\n';
		return;
	}

	if( array != nullptr )
	{
		text += ( bFirst ? " *" : ", *" ) + std::to_string( array->GetArrayLength() ) + " {\n" + indent + "\ta: ";
		AppendArrayValues( text, *array );
		text += '\n';
	}
	else
	{
		text += " {\n";
	}

	for( const FbxNode& child : node.children )
	{
		AppendNodeText( text, child, depth + 1 );
	}
	text += indent + "}\n";
}
} // namespace

FbxProperty FbxProperty::MakeInt32( i32 value )
{
	FbxProperty property;
	property.type    = Type::Int32;
	property.integer = value;
	return property;
}

FbxProperty FbxProperty::MakeInt64( i64 value )
{
	FbxProperty property;
	property.type    = Type::Int64;
	property.integer = value;
	return property;
}

FbxProperty FbxProperty::MakeDouble( double value )
{
	FbxProperty property;
	property.type   = Type::Double;
	property.number = value;
	return property;
}

FbxProperty FbxProperty::MakeString( std::string_view value )
{
	FbxProperty property;
	property.type  = Type::String;
	property.bytes = std::string( value );
	return property;
}

bool FbxProperty::IsArray() const
{
	return type == Type::FloatArray || type == Type::DoubleArray || type == Type::Int64Array || type == Type::Int32Array || type == Type::BoolArray;
}

u64 FbxProperty::GetArrayLength() const
{
	switch( type )
	{
	case Type::FloatArray:
		return floats.size();
	case Type::DoubleArray:
		return doubles.size();
	case Type::Int64Array:
		return int64s.size();
	case Type::Int32Array:
		return int32s.size();
	case Type::BoolArray:
		return bools.size();
	default:
		return 0;
	}
}

const FbxNode* FbxNode::FindChild( std::string_view childName ) const
{
	for( const FbxNode& child : children )
	{
		if( child.name == childName )
			return &child;
	}
	return nullptr;
}

FbxNode* FbxNode::FindChild( std::string_view childName )
{
	return const_cast<FbxNode*>( static_cast<const FbxNode*>( this )->FindChild( childName ) );
}

const FbxNode* FbxDocument::FindNode( std::string_view nodeName ) const
{
	for( const FbxNode& node : nodes )
	{
		if( node.name == nodeName )
			return &node;
	}
	return nullptr;
}

FbxNode* FbxDocument::FindNode( std::string_view nodeName )
{
	return const_cast<FbxNode*>( static_cast<const FbxDocument*>( this )->FindNode( nodeName ) );
}

bool FbxDocument::Read( std::string_view path, FbxDocument& outDocument )
{
	outDocument = FbxDocument();

	std::ifstream file( std::string( path ), std::ios::binary );
	if( !file.is_open() )
	{
		GAIA_ERROR( "FbxDocument: failed to open {}", path );
		return false;
	}

	const std::vector<u8> bytes( ( std::istreambuf_iterator<char>( file ) ), std::istreambuf_iterator<char>() );
	return ReadBytes( bytes, outDocument, path );
}

bool FbxDocument::ReadBytes( const std::vector<u8>& bytes, FbxDocument& outDocument, std::string_view source )
{
	outDocument = FbxDocument();

	if( bytes.size() < kHeaderSize || std::memcmp( bytes.data(), kBinaryMagic, kMagicSize ) != 0 )
	{
		const bool bText = bytes.size() >= 5 && std::memcmp( bytes.data(), "; FBX", 5 ) == 0;
		GAIA_ERROR( "FbxDocument: {} {}", source, bText ? "is a text FBX file, only binary ones can be read" : "is not a binary FBX file" );
		return false;
	}

	FbxDocument document;
	std::memcpy( &document.version, bytes.data() + 23, sizeof( document.version ) );
	const bool bLong = document.version >= kLongOffsetsFrom;

	// Note: The top-level nodes, closed by a record of zeros, then the footer
	ByteReader  reader{ bytes, kHeaderSize };
	std::string error;
	while( reader.GetRemaining() > 0 )
	{
		FbxNode node;
		bool    bIsNull = false;
		if( !ReadNode( reader, bLong, 0, node, bIsNull, error ) )
		{
			GAIA_ERROR( "FbxDocument: {}: {}", source, error );
			return false;
		}
		if( bIsNull )
			break;
		document.nodes.push_back( std::move( node ) );
	}

	if( reader.GetRemaining() >= document.footerCode.size() )
	{
		reader.ReadBytes( document.footerCode.data(), document.footerCode.size() );
	}

	outDocument = std::move( document );
	return true;
}

std::vector<u8> FbxDocument::WriteBytes() const
{
	const bool bLong = version >= kLongOffsetsFrom;

	ByteWriter writer;
	writer.WriteBytes( kBinaryMagic, kMagicSize );
	writer.Write( static_cast<u8>( 0x1a ) );
	writer.Write( static_cast<u8>( 0x00 ) );
	writer.Write( version );

	for( const FbxNode& node : nodes )
	{
		WriteNode( writer, bLong, node );
	}
	writer.WriteNullRecord( bLong );

	// Note: The footer as the FBX SDK and Blender write it: the code, padding to the next 16 bytes, a whole 16 when
	// already there, the version, 120 zeros and the magic end
	writer.WriteBytes( footerCode.data(), footerCode.size() );
	u64 padding = ( ( writer.bytes.size() + 15 ) & ~static_cast<u64>( 15 ) ) - writer.bytes.size();
	if( padding == 0 )
	{
		padding = 16;
	}
	writer.bytes.insert( writer.bytes.end(), padding, 0 );
	writer.Write( version );
	writer.bytes.insert( writer.bytes.end(), 120, 0 );
	writer.WriteBytes( kFooterMagic.data(), kFooterMagic.size() );
	return writer.bytes;
}

bool FbxDocument::Write( std::string_view path ) const
{
	const std::vector<u8> bytes = WriteBytes();

	std::ofstream file( std::string( path ), std::ios::binary );
	if( !file.is_open() )
	{
		GAIA_ERROR( "FbxDocument: failed to open {} for writing", path );
		return false;
	}

	file.write( reinterpret_cast<const char*>( bytes.data() ), static_cast<std::streamsize>( bytes.size() ) );
	if( !file.good() )
	{
		GAIA_ERROR( "FbxDocument: failed to write {}", path );
		return false;
	}
	return true;
}

std::string FbxDocument::ToText() const
{
	// Note: Like a text FBX file, for reading and comparing. Only binary files are read back
	std::string text = "; FBX " + std::to_string( version / 1000 ) + "." + std::to_string( version / 100 % 10 ) + "." + std::to_string( version % 100 ) + " project file\n";
	text += "; Written by gaia3 for reading and comparing\n";
	text += "; ----------------------------------------------------\n";
	for( const FbxNode& node : nodes )
	{
		text += '\n';
		AppendNodeText( text, node, 0 );
	}
	return text;
}

bool FbxDocument::WriteText( std::string_view path ) const
{
	std::ofstream file( std::string( path ), std::ios::binary );
	if( !file.is_open() )
	{
		GAIA_ERROR( "FbxDocument: failed to open {} for writing", path );
		return false;
	}

	file << ToText();
	if( !file.good() )
	{
		GAIA_ERROR( "FbxDocument: failed to write {}", path );
		return false;
	}
	return true;
}
