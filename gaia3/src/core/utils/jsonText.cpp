#include "jsonText.h"

#include <core/system/log.h>
#include <core/utils/containers.h>

#include <filesystem>
#include <fstream>
#include <iterator>

namespace
{
std::string MakeLines( const std::vector<std::string>& lines, u32 depth, char open, char close )
{
	std::string text( 1, open );
	for( u64 i = 0; i < lines.size(); ++i )
	{
		text += i == 0 ? "\n" : ",\n";
		text += std::string( depth + 1, '\t' ) + lines[i];
	}
	if( !lines.empty() )
	{
		text += "\n" + std::string( depth, '\t' );
	}
	return text + close;
}
} // namespace

std::string JsonText::ReadFile( std::string_view path )
{
	std::ifstream file( std::filesystem::path( path ), std::ios::binary );
	return std::string( std::istreambuf_iterator<char>( file ), {} );
}

bool JsonText::WriteFile( std::string_view path, const std::string& text )
{
	const std::filesystem::path filePath( path );
	std::error_code             error;
	std::filesystem::create_directories( filePath.parent_path(), error );

	std::ofstream file( filePath, std::ios::binary );
	file << text;
	return file.good();
}

bool JsonText::Parse( const std::string& text, std::string_view owner, Json::Value& outJson )
{
	Json::CharReaderBuilder builder;
	builder["rejectDupKeys"] = true;

	std::string                    errors;
	const unique<Json::CharReader> reader( builder.newCharReader() );
	if( !reader->parse( text.data(), text.data() + text.size(), &outJson, &errors ) )
	{
		GAIA_ERROR( "{}: it isn't valid JSON\n{}", owner, errors );
		return false;
	}
	return true;
}

bool JsonText::HasOnly( const Json::Value& value, const std::vector<std::string>& names, std::string_view owner )
{
	for( const std::string& name : value.getMemberNames() )
	{
		if( !Contains( names, name ) )
		{
			GAIA_ERROR( "{} has \"{}\", which doesn't exist", owner, name );
			return false;
		}
	}
	return true;
}

std::string JsonText::MakeList( const std::vector<std::string>& items, u32 depth )
{
	return MakeLines( items, depth, '[', ']' );
}

std::string JsonText::MakeObject( const std::vector<std::string>& members, u32 depth )
{
	return MakeLines( members, depth, '{', '}' );
}

std::string JsonText::Quote( const std::string& text )
{
	return Json::valueToQuotedString( text.c_str() );
}
