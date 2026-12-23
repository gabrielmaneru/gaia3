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

class ResourceManager
{
public:
	// Note: The extra folders are between the engine's and the app's, and a later one wins a name they both have
	bool Init( std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths = {} );
	void Shutdown();

	template <typename TResource>
	shared<TResource> FindResource( std::string_view resourceId, bool forceLoad = false );

	// Note: Finds and loads what it names, or its fallback. False when neither can be, true for an empty name
	bool Resolve( ResourceRefBase& reference );
	void Resolve( const std::vector<ResourceRefBase*>& references );

	// Note: Finds the references of one made in code and links it, as loading does for those with a file
	bool LinkResource( Resource& resource );

	template <typename TResource>
	std::vector<std::string> GetResourceNames() const;
	std::vector<std::string> GetResourceNamesByTypeId( u64 typeId ) const;

	// Note: Empty without one
	const std::string& GetAppPath() const { return m_AppPath; }
	const std::string& GetCommonPath() const { return m_CommonPath; }

	// Note: The common, extra and app folders, in the order they are scanned
	const std::vector<std::string>& GetFolders() const { return m_Folders; }

	template <typename TResource>
	bool Editor_SaveResourceAs( const shared<TResource>& resource, std::string_view fileName );

	// Note: Named as a scan would, empty for an unknown type or a name already taken
	std::string Editor_AddFile( std::string_view filePath );

	// Note: Every file of one folder, also those another folder's hide, sorted by name
	template <typename TResource>
	std::vector<ResourceFile> Editor_GetFiles( std::string_view folder ) const;

	// Note: The path of the file an app with only that folder would find, empty without one
	template <typename TResource>
	std::string Editor_FindFile( std::string_view resourceId, std::string_view folder ) const;

	// Note: The one the file is in, empty outside them all
	std::string Editor_FindFolder( std::string_view filePath ) const;

private:
	using ResourceMap = std::unordered_map<std::string, shared<Resource>>;

	shared<Resource> FindResourceByTypeId( u64 typeId, std::string_view resourceId, bool forceLoad );
	shared<Resource> FindRegisteredResource( u64 typeId, std::string_view resourceId ) const;

	// Note: With all its references, and theirs. True for one that is still loading, so two can need each other
	bool LoadResource( Resource& resource );

	bool IsInTypeFolder( std::string_view filePath, const std::string& folder ) const;
	bool WinsNameClash( const Resource::TypeDescriptor& descriptor, const std::string& resourceKey, const std::string& filePath ) const;

	void RegisterResource( u64 typeId, const std::string& resourceKey, shared<Resource> resource );

	bool                      Editor_SaveResourceAsType( u64 typeId, const shared<Resource>& resource, std::string_view fileName );
	void                      Editor_ReleaseResourceEntries( u64 typeId, const shared<Resource>& resource, std::string_view previousPath );
	std::vector<ResourceFile> Editor_GetFilesByTypeId( u64 typeId, std::string_view folder ) const;
	std::string               Editor_FindFileByTypeId( u64 typeId, std::string_view resourceId, std::string_view folder ) const;
	void                      Editor_RecordFile( u64 typeId, const std::string& folder, const std::string& name, const std::string& path );

	std::unordered_map<u64, ResourceMap> m_ResourceMaps;
	std::string                          m_CommonPath;
	std::string                          m_AppPath;
	std::vector<std::string>             m_Folders;
	std::vector<ResourceFile>            m_Editor_Files;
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
std::vector<std::string> ResourceManager::GetResourceNames() const
{
	return GetResourceNamesByTypeId( GetTypeId<TResource>() );
}
