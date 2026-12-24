#include "text.h"

#include <cctype>

std::string ToLower( std::string text )
{
	for( char& character : text )
	{
		// Note: tolower needs the characters above 127 as positive numbers
		character = static_cast<char>( std::tolower( static_cast<unsigned char>( character ) ) );
	}
	return text;
}
