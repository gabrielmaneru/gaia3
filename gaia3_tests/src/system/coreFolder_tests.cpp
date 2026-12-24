#include "testHelpers.h"

#include <core/utils/containers.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

// Note: The app can include the core, but the core can't include the app
TEST( CoreFolderTests, NoFileIncludesTheApp )
{
	const std::filesystem::path root = GAIA3_ASSETS_PATH "../src";

	int                      fileCount = 0;
	std::vector<std::string> found;
	for( const std::filesystem::directory_entry& entry : std::filesystem::recursive_directory_iterator( root / "core" ) )
	{
		if( !entry.is_regular_file() )
			continue;

		++fileCount;
		std::ifstream file( entry.path() );
		std::string   line;
		while( std::getline( file, line ) )
		{
			if( line.starts_with( "#include" ) && line.find( "app/" ) != std::string::npos )
			{
				found.push_back( entry.path().lexically_relative( root / "core" ).generic_string() );
			}
		}
	}
	EXPECT_GT( fileCount, 200 );
	EXPECT_EQ( found, std::vector<std::string>() );
}

// Note: Animation, physics and gfx share the model folder and don't know about each other. Physics only includes the editor's debug drawing
TEST( CoreFolderTests, ModelAnimationAndPhysicsOnlyIncludeWhatTheyBuildOn )
{
	struct FolderRule
	{
		const char*              folder;
		int                      minFileCount;
		std::vector<std::string> allowed;
	};
	const FolderRule rules[] = {
	    { "model", 20, { "math", "model", "system", "utils" } },
	    { "animation", 2, { "animation", "math", "model", "system", "utils" } },
	    { "physics", 20, { "editor", "math", "model", "physics", "system", "utils" } },
	};

	const std::string include = "#include <core/";
	for( const FolderRule& rule : rules )
	{
		int fileCount = 0;
		for( const std::filesystem::directory_entry& entry : std::filesystem::recursive_directory_iterator( std::string( GAIA3_ASSETS_PATH "../src/core/" ) + rule.folder ) )
		{
			if( !entry.is_regular_file() )
				continue;

			++fileCount;
			std::ifstream file( entry.path() );
			std::string   line;
			while( std::getline( file, line ) )
			{
				if( line.starts_with( include ) )
				{
					const std::string folder = line.substr( include.size(), line.find( '/', include.size() ) - include.size() );
					EXPECT_TRUE( Contains( rule.allowed, folder ) ) << entry.path() << ": " << line;
				}
			}
		}
		EXPECT_GE( fileCount, rule.minFileCount ) << rule.folder;
	}
}
