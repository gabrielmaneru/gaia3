#pragma once

#include <core/system/types.h>

#include <json/json.h>

#include <string>
#include <string_view>
#include <vector>

// For the assets that are text files and can be written by hand. The errors start with the owner, which says what was being read
namespace JsonText
{
// Note: Returns an empty text when the file can't be opened
std::string ReadFile( std::string_view path );

// Note: Makes the folders of the path too
bool WriteFile( std::string_view path, const std::string& text );

// Note: Two members with the same name are an error, as the second one would replace the first
bool Parse( const std::string& text, std::string_view owner, Json::Value& outJson );

// Note: A misspelled name is an error instead of being ignored
bool HasOnly( const Json::Value& value, const std::vector<std::string>& names, std::string_view owner );

// Note: Unlike the writer of JsonCpp, these keep the order of the members. The items are already text, and depth is the number of tabs of the
// line where the list or the object starts
std::string MakeList( const std::vector<std::string>& items, u32 depth );
std::string MakeObject( const std::vector<std::string>& members, u32 depth );
std::string Quote( const std::string& text );
} // namespace JsonText
