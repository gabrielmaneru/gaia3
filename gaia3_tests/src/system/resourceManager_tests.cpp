#include "testHelpers.h"

#include <core/system/resourceManager.h>
#include <core/system/resourceRef.h>

#include <fstream>

namespace
{
// Note: A file whose name has "broken" fails to load
class ManagedResource : public Resource
{
	RTTI_DECLARE_RESOURCE( ManagedResource )
public:
	explicit ManagedResource( std::string_view path, ResourceState state = ResourceState::NotLoaded )
	    : Resource( path, state )
	{
	}

protected:
	bool LoadInternal() override { return GetName() != "broken"; }
};

RTTI_DEFINE_RESOURCE( ManagedResource,
                      RTTI_RESOURCE_FOLDER( "managed" ),
                      RTTI_RESOURCE_EXTENSIONS( ".managed" ) )

class OtherManagedResource : public Resource
{
	RTTI_DECLARE_RESOURCE( OtherManagedResource )
public:
	explicit OtherManagedResource( std::string_view path, ResourceState state = ResourceState::NotLoaded )
	    : Resource( path, state )
	{
	}
};

RTTI_DEFINE_RESOURCE( OtherManagedResource,
                      RTTI_RESOURCE_FOLDER( "othermanaged" ),
                      RTTI_RESOURCE_EXTENSIONS( ".othermanaged" ) )

// Note: Its file has the names of the resources that it needs. A ? before a name means that it can work without it. "fallback" replaces the
// ones that can't be found
class LinkedResource : public Resource
{
	RTTI_DECLARE_RESOURCE( LinkedResource )
public:
	explicit LinkedResource( std::string_view path, ResourceState state = ResourceState::NotLoaded )
	    : Resource( path, state )
	{
	}

	struct Need
	{
		ResourceRef<LinkedResource> resource;
		bool                        bOptional = false;
	};

	std::vector<Need> needs;
	int               readCount = 0;

	// Note: The names of the resources that were linked before this one
	std::vector<std::string> linkedBefore;

protected:
	bool LoadInternal() override
	{
		++readCount;
		std::ifstream file{ std::string( GetPath() ) };
		std::string   word;
		while( file >> word )
		{
			const bool bOptional = word.starts_with( "?" );
			needs.push_back( { ResourceRef<LinkedResource>( bOptional ? word.substr( 1 ) : word, "fallback" ), bOptional } );
		}
		return true;
	}

	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override
	{
		for( Need& need : needs )
		{
			outReferences.push_back( &need.resource );
		}
	}

	bool LinkInternal() override
	{
		for( const Need& need : needs )
		{
			if( need.resource.Get() == nullptr && !need.bOptional )
				return false;

			if( need.resource.Get() != nullptr && need.resource.Get()->IsLoaded() )
			{
				linkedBefore.emplace_back( need.resource.Get()->GetName() );
			}
		}
		return true;
	}

	bool UnloadInternal() override
	{
		needs.clear();
		return true;
	}
};

RTTI_DEFINE_RESOURCE( LinkedResource,
                      RTTI_RESOURCE_FOLDER( "linked" ),
                      RTTI_RESOURCE_EXTENSIONS( ".linked" ) )
} // namespace

TEST( ResourceManagerTests, FindsResourcesWithOrWithoutExtension )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_NE( manager.FindResource<ManagedResource>( "item" ), nullptr );
	EXPECT_NE( manager.FindResource<ManagedResource>( "item.managed" ), nullptr );
}

TEST( ResourceManagerTests, ScansSubfoldersAndFindsByRelativePathOrName )
{
	ScopedTempDir directory;
	directory.Write( "models/props/crate.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> byPath = manager.FindResource<ManagedResource>( "models/props/crate" );
	shared<ManagedResource> byName = manager.FindResource<ManagedResource>( "crate.managed" );

	ASSERT_NE( byPath, nullptr );
	EXPECT_EQ( byPath, byName );
}

TEST( ResourceManagerTests, ResourcesInTheirFolderAreNamedWithoutIt )
{
	ScopedTempDir directory;
	directory.Write( "managed/item.managed", "" );
	directory.Write( "managed/nested/deep.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "item", "nested/deep" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
	EXPECT_NE( manager.FindResource<ManagedResource>( "item" ), nullptr );
	EXPECT_NE( manager.FindResource<ManagedResource>( "nested/deep" ), nullptr );
}

TEST( ResourceManagerTests, FilesMadeWhileRunningCanBeAdded )
{
	ScopedTempDir directory;
	directory.Write( "managed/old.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	EXPECT_EQ( manager.GetAppPath(), directory.GetPath() );

	const std::string path = directory.Write( "managed/made/new.managed", "" );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "made/new" ), nullptr );
	EXPECT_EQ( manager.Editor_AddFile( path ), "made/new" );
	EXPECT_NE( manager.FindResource<ManagedResource>( "made/new", true ), nullptr );

	EXPECT_EQ( manager.Editor_AddFile( path ), "" );
	EXPECT_EQ( manager.Editor_AddFile( directory.Write( "notes.txt", "" ) ), "" );
}

TEST( ResourceManagerTests, TheTypeFolderCanStillBeWrittenWhenFinding )
{
	ScopedTempDir directory;
	directory.Write( "managed/item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "managed/item" ), resource );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "managed/item.managed" ), resource );
}

TEST( ResourceManagerTests, ResourcesInAnotherFolderKeepTheirWholePath )
{
	ScopedTempDir directory;
	directory.Write( "othermanaged/stray.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "othermanaged/stray" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
	EXPECT_TRUE( manager.FindResource<ManagedResource>( "othermanaged/stray", true )->IsLoaded() );
}

TEST( ResourceManagerTests, TheTypeFolderWinsOverAFileWithTheSameNameInAnotherFolder )
{
	ScopedTempDir     directory;
	const std::string inFolder = directory.Write( "managed/othermanaged/foo.managed", "" );
	const std::string stray    = directory.Write( "othermanaged/foo.managed", "" );

	LogCapture log;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "othermanaged/foo" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "othermanaged/foo", true );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), inFolder ) );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "foo" ), resource );
	EXPECT_TRUE( log.Contains( "warning: ResourceManager: ignoring" ) );
	EXPECT_TRUE( log.Contains( std::filesystem::path( stray ).filename().string() ) );
}

TEST( ResourceManagerTests, TheTypeFolderWinsOverAFileInTheRoot )
{
	ScopedTempDir     directory;
	const std::string inFolder = directory.Write( "managed/item.managed", "" );
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), inFolder ) );
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>().size(), 1u );
}

TEST( ResourceManagerTests, ACommonFileInTheTypeFolderWinsOverAnAppFileOutsideIt )
{
	ScopedTempDir     directory;
	const std::string inFolder = directory.Write( "common/managed/item.managed", "" );
	directory.Write( "app/item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( directory.PathTo( "common" ), directory.PathTo( "app" ) ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), inFolder ) );
}

TEST( ResourceManagerTests, AnAppFileInTheTypeFolderWinsOverACommonFileOutsideIt )
{
	ScopedTempDir directory;
	directory.Write( "common/item.managed", "" );
	const std::string inFolder = directory.Write( "app/managed/item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( directory.PathTo( "common" ), directory.PathTo( "app" ) ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), inFolder ) );
}

TEST( ResourceManagerTests, AppOverridingCommonInsideTheTypeFolderIsNotAWarning )
{
	ScopedTempDir directory;
	directory.Write( "common/managed/item.managed", "" );
	const std::string appFile = directory.Write( "app/managed/item.managed", "" );

	LogCapture log;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( directory.PathTo( "common" ), directory.PathTo( "app" ) ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), appFile ) );
	EXPECT_FALSE( log.Contains( "warning" ) );
}

TEST( ResourceManagerTests, OnlyTheWholeFolderNameIsTrimmed )
{
	ScopedTempDir directory;
	directory.Write( "managed_extra/item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "managed_extra/item" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
}

TEST( ResourceManagerTests, SavingWritesIntoTheTypeFolder )
{
	ScopedTempDir directory;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = new_shared<ManagedResource>( "", ResourceState::New );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "saved.managed" ) );

	EXPECT_TRUE( std::filesystem::is_directory( directory.PathTo( "managed" ) ) );
	EXPECT_EQ( std::filesystem::path( resource->GetPath() ), std::filesystem::path( directory.GetPath() ) / "managed" / "saved.managed" );

	const std::vector<std::string> expected = { "saved" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
}

TEST( ResourceManagerTests, ExtensionsMatchIgnoringCaseWhenScanning )
{
	ScopedTempDir directory;
	directory.Write( "upper.MANAGED", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_NE( manager.FindResource<ManagedResource>( "upper" ), nullptr );
}

TEST( ResourceManagerTests, IgnoresFilesWithUnknownExtensions )
{
	ScopedTempDir directory;
	directory.Write( "notes.unknownextension", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "notes" ), nullptr );
}

TEST( ResourceManagerTests, MissingFoldersAreNotAnError )
{
	ScopedTempDir directory;

	ResourceManager manager;
	EXPECT_TRUE( manager.Init( directory.PathTo( "missing_common" ), directory.PathTo( "missing_app" ) ) );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "anything" ), nullptr );
}

TEST( ResourceManagerTests, UnknownResourcesAreNotFound )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "other" ), nullptr );
}

TEST( ResourceManagerTests, ResourcesAreSeparatedByType )
{
	ScopedTempDir directory;
	directory.Write( "shared.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_NE( manager.FindResource<ManagedResource>( "shared" ), nullptr );
	EXPECT_EQ( manager.FindResource<OtherManagedResource>( "shared" ), nullptr );
}

TEST( ResourceManagerTests, AppResourcesOverrideCommonResources )
{
	ScopedTempDir directory;
	directory.Write( "common/item.managed", "" );
	const std::string appFile = directory.Write( "app/item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( directory.PathTo( "common" ), directory.PathTo( "app" ) ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( std::filesystem::equivalent( resource->GetPath(), appFile ) );
}

TEST( ResourceManagerTests, ExtraFoldersAreBetweenCommonAndApp )
{
	ScopedTempDir directory;
	for( const char* file : { "common/managed/all.managed", "first/managed/all.managed", "second/managed/all.managed", "app/managed/all.managed", "common/managed/extra.managed", "first/managed/extra.managed", "second/managed/extra.managed" } )
	{
		directory.Write( file, "" );
	}

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( directory.PathTo( "common" ), directory.PathTo( "app" ), { directory.PathTo( "first" ), directory.PathTo( "second" ) } ) );
	EXPECT_TRUE( std::filesystem::equivalent( manager.FindResource<ManagedResource>( "all" )->GetPath(), directory.PathTo( "app/managed/all.managed" ) ) );
	EXPECT_TRUE( std::filesystem::equivalent( manager.FindResource<ManagedResource>( "extra" )->GetPath(), directory.PathTo( "second/managed/extra.managed" ) ) );

	// Note: Files are only saved in the app's folder
	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "extra", true );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "extra.managed" ) );
	EXPECT_EQ( manager.Editor_FindFolder( resource->GetPath() ), directory.PathTo( "app" ) );
}

TEST( ResourceManagerTests, EachFolderListsItsFilesEvenHiddenOnes )
{
	ScopedTempDir directory;
	directory.Write( "common/managed/item.managed", "" );
	directory.Write( "extra/managed/zebra.managed", "" );
	directory.Write( "extra/managed/item.managed", "" );
	directory.Write( "extra/props/crate.managed", "" );
	directory.Write( "extra/managed/other.othermanaged", "" );

	ResourceManager   manager;
	const std::string common = directory.PathTo( "common" );
	const std::string extra  = directory.PathTo( "extra" );
	ASSERT_TRUE( manager.Init( common, "", { extra } ) );
	EXPECT_TRUE( manager.GetFolders() == ( std::vector<std::string>{ common, extra } ) );

	const std::vector<ResourceFile> files = manager.Editor_GetFiles<ManagedResource>( extra );
	ASSERT_EQ( files.size(), 3u );
	EXPECT_EQ( files[0].name, "item" );
	EXPECT_EQ( files[1].name, "props/crate" );
	EXPECT_EQ( files[2].name, "zebra" );
	ASSERT_EQ( manager.Editor_GetFiles<ManagedResource>( common ).size(), 1u );
	EXPECT_TRUE( std::filesystem::equivalent( manager.Editor_GetFiles<ManagedResource>( common )[0].path, directory.PathTo( "common/managed/item.managed" ) ) );

	EXPECT_TRUE( std::filesystem::equivalent( manager.Editor_FindFile<ManagedResource>( "item.managed", common ), directory.PathTo( "common/managed/item.managed" ) ) );
	EXPECT_TRUE( std::filesystem::equivalent( manager.Editor_FindFile<ManagedResource>( "managed/item", extra ), directory.PathTo( "extra/managed/item.managed" ) ) );
	EXPECT_TRUE( std::filesystem::equivalent( manager.Editor_FindFile<ManagedResource>( "crate", extra ), directory.PathTo( "extra/props/crate.managed" ) ) );
	EXPECT_EQ( manager.Editor_FindFile<ManagedResource>( "zebra", common ), "" );
	EXPECT_EQ( manager.Editor_FindFile<ManagedResource>( "", extra ), "" );

	// Note: A new file is listed once in its folder, even when another folder already has that name
	const std::string added = directory.Write( "common/managed/zebra.managed", "" );
	EXPECT_EQ( manager.Editor_AddFile( added ), "" );
	EXPECT_EQ( manager.Editor_AddFile( added ), "" );
	EXPECT_EQ( manager.Editor_GetFiles<ManagedResource>( common ).size(), 2u );
	EXPECT_EQ( manager.Editor_FindFolder( added ), common );
	EXPECT_EQ( manager.Editor_FindFolder( directory.PathTo( "elsewhere/item.managed" ) ), "" );
}

TEST( ResourceManagerTests, AFolderGivenTwiceIsScannedOnceInItsLastPlace )
{
	ScopedTempDir directory;
	directory.Write( "labs/managed/item.managed", "" );
	directory.Write( "other/managed/item.managed", "" );

	ResourceManager   manager;
	const std::string labs = directory.PathTo( "labs" );
	const std::string same = directory.PathTo( "other/../labs/" );
	ASSERT_TRUE( manager.Init( labs, same, { labs, directory.PathTo( "other" ) } ) );
	EXPECT_TRUE( manager.GetFolders() == ( std::vector<std::string>{ directory.PathTo( "other" ), same } ) );
	EXPECT_EQ( manager.GetCommonPath(), same );
	EXPECT_EQ( manager.Editor_GetFiles<ManagedResource>( same ).size(), 1u );
	EXPECT_TRUE( std::filesystem::equivalent( manager.FindResource<ManagedResource>( "item" )->GetPath(), directory.PathTo( "labs/managed/item.managed" ) ) );
}

TEST( ResourceManagerTests, ResourcesStayUnloadedWithoutForceLoad )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item" );
	ASSERT_NE( resource, nullptr );
	EXPECT_FALSE( resource->IsLoaded() );
}

TEST( ResourceManagerTests, ForceLoadLoadsTheResource )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item", true );
	ASSERT_NE( resource, nullptr );
	EXPECT_TRUE( resource->IsLoaded() );
}

TEST( ResourceManagerTests, ForceLoadReturnsTheSameResourceEveryTime )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> first  = manager.FindResource<ManagedResource>( "item", true );
	shared<ManagedResource> second = manager.FindResource<ManagedResource>( "item", true );

	ASSERT_NE( first, nullptr );
	EXPECT_EQ( first, second );
}

TEST( ResourceManagerTests, ForceLoadReturnsNullWhenLoadingFails )
{
	ScopedTempDir directory;
	directory.Write( "broken.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "broken", true ), nullptr );
	EXPECT_NE( manager.FindResource<ManagedResource>( "broken" ), nullptr );
}

TEST( ResourceManagerTests, ShutdownUnloadsAndForgetsResources )
{
	ScopedTempDir directory;
	directory.Write( "item.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "item", true );
	ASSERT_NE( resource, nullptr );

	manager.Shutdown();

	EXPECT_FALSE( resource->IsLoaded() );
	EXPECT_EQ( manager.FindResource<ManagedResource>( "item" ), nullptr );
}

TEST( ResourceManagerTests, InitForgetsThePreviousScan )
{
	ScopedTempDir directory;
	directory.Write( "first/one.managed", "" );
	directory.Write( "second/two.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.PathTo( "first" ) ) );
	ASSERT_TRUE( manager.Init( "", directory.PathTo( "second" ) ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "one" ), nullptr );
	EXPECT_NE( manager.FindResource<ManagedResource>( "two" ), nullptr );
}

TEST( ResourceManagerTests, SavedResourcesCanBeFoundByTheirNewName )
{
	ScopedTempDir directory;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = new_shared<ManagedResource>( "", ResourceState::New );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "saved.managed" ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "saved" ), resource );
	EXPECT_TRUE( resource->IsLoaded() );
}

TEST( ResourceManagerTests, SavingUnderANewNameKeepsTheOldFileAvailable )
{
	ScopedTempDir     directory;
	const std::string oldFile = directory.Write( "old.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "old", true );
	ASSERT_NE( resource, nullptr );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "new.managed" ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "new" ), resource );

	shared<ManagedResource> oldResource = manager.FindResource<ManagedResource>( "old" );
	ASSERT_NE( oldResource, nullptr );
	EXPECT_NE( oldResource, resource );
	EXPECT_FALSE( oldResource->IsLoaded() );
	EXPECT_TRUE( std::filesystem::equivalent( oldResource->GetPath(), oldFile ) );
}

TEST( ResourceManagerTests, SavingOverTheSameNameKeepsOneResource )
{
	ScopedTempDir directory;
	directory.Write( "same.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = manager.FindResource<ManagedResource>( "same", true );
	ASSERT_NE( resource, nullptr );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "same.managed" ) );

	EXPECT_EQ( manager.FindResource<ManagedResource>( "same" ), resource );
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>().size(), 1u );
}

TEST( ResourceManagerTests, SaveFailsWithoutResourceNameOrAppPath )
{
	ScopedTempDir           directory;
	shared<ManagedResource> resource = new_shared<ManagedResource>( "", ResourceState::New );

	ResourceManager noAppPath;
	ASSERT_TRUE( noAppPath.Init( "", "" ) );
	EXPECT_FALSE( noAppPath.Editor_SaveResourceAs<ManagedResource>( resource, "file.managed" ) );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	EXPECT_FALSE( manager.Editor_SaveResourceAs<ManagedResource>( nullptr, "file.managed" ) );
	EXPECT_FALSE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "" ) );
}

TEST( ResourceManagerTests, GetResourceNamesListsOneTypeInOrder )
{
	ScopedTempDir directory;
	directory.Write( "zebra.managed", "" );
	directory.Write( "nested/apple.managed", "" );
	directory.Write( "other.othermanaged", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "nested/apple", "zebra" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
}

TEST( ResourceManagerTests, GetResourceNamesIsEmptyForUnusedTypes )
{
	ResourceManager manager;

	EXPECT_TRUE( manager.GetResourceNames<ManagedResource>().empty() );
}

TEST( ResourceManagerTests, SavedResourcesAppearInTheNames )
{
	ScopedTempDir directory;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	shared<ManagedResource> resource = new_shared<ManagedResource>( "", ResourceState::New );
	ASSERT_TRUE( manager.Editor_SaveResourceAs<ManagedResource>( resource, "saved.managed" ) );

	const std::vector<std::string> expected = { "saved" };
	EXPECT_EQ( manager.GetResourceNames<ManagedResource>(), expected );
}

TEST( ResourceManagerTests, ABrokenFileIsReadOnce )
{
	ScopedTempDir directory;
	directory.Write( "managed/broken.managed", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	LogCapture log;
	EXPECT_EQ( manager.FindResource<ManagedResource>( "managed/broken.managed", true ), nullptr );

	const std::string output = log.GetOutput();
	const std::string error  = "Failed to load resource";
	EXPECT_NE( output.find( error ), std::string::npos );
	EXPECT_EQ( output.find( error ), output.rfind( error ) );
}

TEST( ResourceLinkTests, WhatAResourceNeedsIsLinkedBeforeIt )
{
	ScopedTempDir directory;
	directory.Write( "house.linked", "wall roof" );
	directory.Write( "wall.linked", "brick" );
	directory.Write( "roof.linked", "brick" );
	directory.Write( "brick.linked", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const shared<LinkedResource> house = manager.FindResource<LinkedResource>( "house", true );
	ASSERT_NE( house, nullptr );
	EXPECT_TRUE( house->IsLoaded() );
	EXPECT_EQ( house->linkedBefore, std::vector<std::string>( { "wall", "roof" } ) );

	const shared<LinkedResource> brick = manager.FindResource<LinkedResource>( "brick" );
	EXPECT_EQ( manager.FindResource<LinkedResource>( "wall" )->needs[0].resource.Get(), brick );
	EXPECT_EQ( manager.FindResource<LinkedResource>( "roof" )->needs[0].resource.Get(), brick );
	EXPECT_EQ( brick->readCount, 1 );
}

TEST( ResourceLinkTests, FindingWithoutLoadingReadsNothing )
{
	ScopedTempDir directory;
	directory.Write( "house.linked", "wall" );
	directory.Write( "wall.linked", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_EQ( manager.FindResource<LinkedResource>( "house" )->readCount, 0 );
	EXPECT_EQ( manager.FindResource<LinkedResource>( "wall" )->readCount, 0 );
}

TEST( ResourceLinkTests, TwoThatNeedEachOtherBothLoadAndAreDeleted )
{
	ScopedTempDir directory;
	directory.Write( "egg.linked", "chicken" );
	directory.Write( "chicken.linked", "egg" );
	directory.Write( "self.linked", "self" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	std::weak_ptr<LinkedResource> egg     = manager.FindResource<LinkedResource>( "egg", true );
	std::weak_ptr<LinkedResource> chicken = manager.FindResource<LinkedResource>( "chicken" );
	std::weak_ptr<LinkedResource> self    = manager.FindResource<LinkedResource>( "self", true );
	ASSERT_FALSE( egg.expired() || chicken.expired() || self.expired() );
	EXPECT_TRUE( egg.lock()->IsLoaded() );
	EXPECT_TRUE( chicken.lock()->IsLoaded() );
	EXPECT_TRUE( self.lock()->IsLoaded() );
	EXPECT_EQ( chicken.lock()->needs[0].resource.Get(), egg.lock() );

	manager.Shutdown();
	EXPECT_TRUE( egg.expired() );
	EXPECT_TRUE( chicken.expired() );
	EXPECT_TRUE( self.expired() );
}

TEST( ResourceLinkTests, TheFallbackIsUsedForOneThatCannotBeFound )
{
	ScopedTempDir directory;
	directory.Write( "house.linked", "missing wall" );
	directory.Write( "wall.linked", "" );
	directory.Write( "fallback.linked", "" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const shared<LinkedResource> house = manager.FindResource<LinkedResource>( "house", true );
	ASSERT_NE( house, nullptr );
	EXPECT_TRUE( house->needs[0].resource.UsesFallback() );
	EXPECT_EQ( house->needs[0].resource.GetName(), "missing" );
	EXPECT_EQ( house->needs[0].resource.Get()->GetName(), "fallback" );
	EXPECT_FALSE( house->needs[1].resource.UsesFallback() );
}

TEST( ResourceLinkTests, EachResourceDecidesWhetherItCanDoWithoutOne )
{
	ScopedTempDir directory;
	directory.Write( "tent.linked", "?missing" );
	directory.Write( "house.linked", "missing" );
	directory.Write( "street.linked", "tent house" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	const shared<LinkedResource> tent = manager.FindResource<LinkedResource>( "tent", true );
	ASSERT_NE( tent, nullptr );
	EXPECT_EQ( tent->needs[0].resource.Get(), nullptr );

	// Note: A resource also fails when one that it needs is missing something
	EXPECT_EQ( manager.FindResource<LinkedResource>( "house", true ), nullptr );
	EXPECT_EQ( manager.FindResource<LinkedResource>( "street", true ), nullptr );
}

TEST( ResourceLinkTests, OneThatCouldNotBeLinkedCanLoadAgain )
{
	ScopedTempDir directory;
	directory.Write( "house.linked", "wall" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	ASSERT_EQ( manager.FindResource<LinkedResource>( "house", true ), nullptr );

	const shared<LinkedResource> house = manager.FindResource<LinkedResource>( "house" );
	EXPECT_EQ( house->GetState(), ResourceState::NotLoaded );
	EXPECT_TRUE( house->needs.empty() );

	manager.Editor_AddFile( directory.Write( "wall.linked", "" ) );
	EXPECT_EQ( manager.FindResource<LinkedResource>( "house", true ), house );
	EXPECT_TRUE( house->IsLoaded() );
	EXPECT_EQ( house->needs.size(), 1u );
}

TEST( ResourceLinkTests, LoadedWithoutTheManagerItsReferencesAreMissing )
{
	ScopedTempDir  directory;
	LinkedResource house( directory.Write( "house.linked", "wall" ) );
	LinkedResource tent( directory.Write( "tent.linked", "?wall" ) );

	EXPECT_FALSE( house.Load() );
	EXPECT_TRUE( tent.Load() );
}
