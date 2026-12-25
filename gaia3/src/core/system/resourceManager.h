#pragma once

#include <core/system/resource.h>
#include <core/system/type_id.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

class ResourceRefBase;

struct ResourceFile
{
	u64         typeId = 0;
	std::string folder;
	std::string name;
	std::string path;
};

// Finds resources by name, which is the one of their file without the extension, in any folder inside an assets folder. When two files of a type
// have the same name in one assets folder, the first by path keeps it and the other is named by its path
class ResourceManager
{
public:
	// Note: The extra folders go between the engine's and the app's. When a name is repeated, the last folder wins
	bool Init( std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths = {} );
	void Shutdown();

	template <typename TResource>
	shared<TResource> FindResource( std::string_view resourceId, bool forceLoad = false );

	// Note: Finds and loads the resource it names, or its fallback. Returns false when neither works, and true for an empty name
	bool Resolve( ResourceRefBase& reference );
	void Resolve( const std::vector<ResourceRefBase*>& references );

	// Note: For a resource made from code. Finds its references and links it, as loading does for the ones with a file
	bool LinkResource( Resource& resource );

	template <typename TResource>
	std::vector<std::string> GetResourceNames() const;
	std::vector<std::string> GetResourceNamesByTypeId( u64 typeId ) const;

	// Note: Empty when there isn't one
	const std::string& GetAppPath() const { return m_AppPath; }
	const std::string& GetCommonPath() const { return m_CommonPath; }

	// Note: The common, extra and app folders, in that order
	const std::vector<std::string>& GetFolders() const { return m_Folders; }

	template <typename TResource>
	bool Editor_SaveResourceAs( const shared<TResource>& resource, std::string_view fileName );

	// Note: Returns the name of the resource, or an empty one when the type isn't known or the name is taken
	std::string Editor_AddFile( std::string_view filePath );

	// Note: Every file of a folder sorted by name, even those that another folder replaces
	template <typename TResource>
	std::vector<ResourceFile> Editor_GetFiles( std::string_view folder ) const;

	// Note: The path of the file that an app with only that folder would use. Empty when there is none
	template <typename TResource>
	std::string Editor_FindFile( std::string_view resourceId, std::string_view folder ) const;

	// Note: Where a file goes in an assets folder. One that is there already is replaced, and a name with folders goes to those. Otherwise it goes
	// next to the other file, or to the folder of its type when that one is shared too, isn't given or is in another assets folder
	template <typename TResource>
	std::string Editor_GetSavePath( std::string_view fileName, std::string_view folder, std::string_view nextTo = "" ) const;

	// Note: The folder that has the file. Empty when it isn't in any
	std::string Editor_FindFolder( std::string_view filePath ) const;

private:
	using ResourceMap = std::unordered_map<std::string, shared<Resource>>;

	shared<Resource> FindResourceByTypeId( u64 typeId, std::string_view resourceId, bool forceLoad );
	shared<Resource> FindRegisteredResource( u64 typeId, std::string_view resourceId ) const;

	// Note: Also loads its references, and theirs. Returns true for one that is still loading, as two resources can need each other
	bool LoadResource( Resource& resource );

	// Note: Returns the name of the resource. A file that was already added keeps the one it has
	std::string AddFile( u64 typeId, const std::string& folder, const std::string& path );
	void        RegisterResource( u64 typeId, const std::string& resourceKey, shared<Resource> resource );

	bool                      Editor_SaveResourceAsType( u64 typeId, const shared<Resource>& resource, std::string_view fileName );
	void                      Editor_ReleaseResourceEntries( u64 typeId, const shared<Resource>& resource, std::string_view previousPath );
	std::vector<ResourceFile> Editor_GetFilesByTypeId( u64 typeId, std::string_view folder ) const;
	std::string               Editor_FindFileByTypeId( u64 typeId, std::string_view resourceId, std::string_view folder ) const;
	std::string               Editor_GetSavePathByTypeId( u64 typeId, std::string_view fileName, std::string_view folder, std::string_view nextTo ) const;

	std::unordered_map<u64, ResourceMap> m_ResourceMaps;
	std::string                          m_CommonPath;
	std::string                          m_AppPath;
	std::vector<std::string>             m_Folders;
	std::vector<ResourceFile>            m_Files;
};

template <typename TResource>
shared<TResource> ResourceManager::FindResource( std::string_view resourceId, bool forceLoad )
{
	shared<Resource> resource = FindResourceByTypeId( GetTypeId<TResource>(), resourceId, forceLoad );
	return resource != nullptr ? std::static_pointer_cast<TResource>( resource ) : nullptr;
}

template <typename TResource>
bool ResourceManager::Editor_SaveResourceAs( const shared<TResource>& resource, std::string_view fileName )
{
	return Editor_SaveResourceAsType( GetTypeId<TResource>(), resource, fileName );
}

template <typename TResource>
std::vector<ResourceFile> ResourceManager::Editor_GetFiles( std::string_view folder ) const
{
	return Editor_GetFilesByTypeId( GetTypeId<TResource>(), folder );
}

template <typename TResource>
std::string ResourceManager::Editor_FindFile( std::string_view resourceId, std::string_view folder ) const
{
	return Editor_FindFileByTypeId( GetTypeId<TResource>(), resourceId, folder );
}

template <typename TResource>
std::string ResourceManager::Editor_GetSavePath( std::string_view fileName, std::string_view folder, std::string_view nextTo ) const
{
	return Editor_GetSavePathByTypeId( GetTypeId<TResource>(), fileName, folder, nextTo );
}

template <typename TResource>
std::vector<std::string> ResourceManager::GetResourceNames() const
{
	return GetResourceNamesByTypeId( GetTypeId<TResource>() );
}
