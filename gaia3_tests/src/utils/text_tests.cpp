#include "testHelpers.h"

#include <core/utils/text.h>

TEST( TextTests, ToLowerOnlyChangesTheCapitalLetters )
{
	EXPECT_EQ( ToLower( ".FBX" ), ".fbx" );
	EXPECT_EQ( ToLower( "Model 2.gModel" ), "model 2.gmodel" );
	EXPECT_EQ( ToLower( "" ), "" );
}
