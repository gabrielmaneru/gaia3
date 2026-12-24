#include "resourceManager.h"

#include <core/system/log.h>
#include <core/system/resourceRef.h>
#include <core/utils/text.h>

#include <algorithm>
#include <filesystem>
#include <iterator>

namespace
{
std::string RemoveTypeFolder( const std::string& resourceKey, const std::string& folder )
{
	const std::string folderPrefix = folder + "/";
	return resourceKey.starts_with( folderPrefix ) ? resourceKey.substr( folderPrefix.size() ) : resourceKey;
}

// Note: Files outside the folder of their type keep their whole relative path as their name
std::string BuildResourceKey( const std::filesystem::path& rootPath, const std::filesystem::path& filePath, const std::string& folder )
{
	std::error_code       ec;
	std::filesystem::path relativePath = std::filesystem::relative( filePath, rootPath, ec );
	if( ec )
		relativePath = filePath.filename();

	relativePath.replace_extension();
	return RemoveTypeFolder( relativePath.generic_string(), folder );
}
} // namespace

bool ResourceManager::Init( std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths )
{
	Shutdown();
	m_CommonPath = commonPath;
	m_AppPath    = appPath;

	m_Folders = { m_CommonPath };
	m_Folders.insert( m_Folders.end(), extraPaths.begin(), extraPaths.end() );
	m_Folders.push_back( m_AppPath );
	std::erase( m_Folders, "" );

	// Note: When a folder is given twice, only the last one counts
	for( u64 i = 0; i < m_Folders.size(); ++i )
	{
		for( u64 later = i + 1; later < m_Folders.size(); ++later )
		{
			std::error_code ec;
			if( !std::filesystem::equivalent( m_Folders[i], m_Folders[later], ec ) )
				continue;

			m_CommonPath = m_Folders[i] == m_CommonPath ? m_Folders[later] : m_CommonPath;
			m_Folders.erase( m_Folders.begin() + static_cast<i64>( i ) );
			--i;
			break;
		}
	}

	auto scanPath = [this]( const std::string& rootPath ) {
		std::filesystem::path root( rootPath );
		if( !std::filesystem::exists( root ) || !std::filesystem::is_directory( root ) )
		{
			GAIA_WARN( "ResourceManager: folder {} not found, skipping it", rootPath );
			return;
		}

		u64 resourceCount = 0;
		for( const std::filesystem::directory_entry& entry :
		     std::filesystem::recursive_directory_iterator( root, std::filesystem::directory_options::skip_permission_denied ) )
		{
			if( !entry.is_regular_file() )
				continue;

			const std::filesystem::path&    filePath      = entry.path();
			std::string                     fileExtension = ToLower( filePath.extension().string() );
			const Resource::TypeDescriptor* descriptor    = Resource::FindResourceTypeByExtension( fileExtension );
			if( descriptor == nullptr )
				continue;

			std::string resourceKey = BuildResourceKey( root, filePath, descriptor->Folder );
			if( resourceKey.empty() )
				resourceKey = filePath.stem().string();

			Editor_RecordFile( descriptor->TypeId, rootPath, resourceKey, filePath.string() );
			if( !WinsNameClash( *descriptor, resourceKey, filePath.string() ) )
				continue;

			RegisterResource( descriptor->TypeId, resourceKey, descriptor->Create( filePath.string() ) );
			++resourceCount;
		}

		GAIA_INFO( "ResourceManager: found {} resources in {}", resourceCount, rootPath );
	};

	for( const std::string& folder : GetFolders() )
	{
		scanPath( folder );
	}

	return true;
}

void ResourceManager::Shutdown()
{
	for( auto& [_, resourceMap] : m_ResourceMaps )
	{
		for( auto& [__, resource] : resourceMap )
		{
			if( resource != nullptr )
				resource->Unload();
		}
	}

	m_ResourceMaps.clear();
	m_Folders.clear();
	m_Editor_Files.clear();
}

bool ResourceManager::Resolve( ResourceRefBase& reference )
{
	reference.Release();
	if( reference.GetName().empty() )
		return true;

	const u64 typeId     = reference.GetResourceTypeId();
	reference.m_Resource = FindResourceByTypeId( typeId, reference.GetName(), true );
	if( reference.m_Resource == nullptr && !reference.GetFallbackName().empty() )
	{
		reference.m_Resource      = FindResourceByTypeId( typeId, reference.GetFallbackName(), true );
		reference.m_bUsesFallback = reference.m_Resource != nullptr;
	}
	return reference.m_Resource != nullptr;
}

void ResourceManager::Resolve( const std::vector<ResourceRefBase*>& references )
{
	for( ResourceRefBase* reference : references )
	{
		Resolve( *reference );
	}
}

bool ResourceManager::LinkResource( Resource& resource )
{
	std::vector<ResourceRefBase*> references;
	resource.GetReferences( references );
	Resolve( references );
	return resource.LinkInternal();
}

shared<Resource> ResourceManager::FindResourceByTypeId( u64 typeId, std::string_view resourceId, bool forceLoad )
{
	const shared<Resource> resource = FindRegisteredResource( typeId, resourceId );
	if( resource == nullptr || ( forceLoad && !LoadResource( *resource ) ) )
		return {};

	return resource;
}

bool ResourceManager::LoadResource( Resource& resource )
{
	if( resource.GetState() == ResourceState::Loaded || resource.GetState() == ResourceState::Loading )
		return true;

	if( !resource.Read() )
		return false;

	std::vector<ResourceRefBase*> references;
	resource.GetReferences( references );
	Resolve( references );
	return resource.Link();
}

shared<Resource> ResourceManager::FindRegisteredResource( u64 typeId, std::string_view resourceId ) const
{
	const std::string resourceIdString( resourceId );

	auto typeIt = m_ResourceMaps.find( typeId );
	if( typeIt == m_ResourceMaps.end() )
		return {};

	const ResourceMap& resourceMap = typeIt->second;

	auto tryFindKey = [&]( const std::string& key ) -> shared<Resource> {
		auto resourceIt = resourceMap.find( key );
		return resourceIt != resourceMap.end() ? resourceIt->second : nullptr;
	};

	if( shared<Resource> resource = tryFindKey( resourceIdString ) )
		return resource;

	std::filesystem::path requestedPath( resourceIdString );
	const std::string     requestedGeneric = requestedPath.generic_string();
	if( requestedGeneric != resourceIdString )
	{
		if( shared<Resource> resource = tryFindKey( requestedGeneric ) )
			return resource;
	}

	std::filesystem::path noExtPath = requestedPath;
	noExtPath.replace_extension();
	const std::string requestedKeyNoExt = noExtPath.generic_string();
	if( !requestedKeyNoExt.empty() )
	{
		if( shared<Resource> resource = tryFindKey( requestedKeyNoExt ) )
			return resource;

		// Note: Older levels reference resources like "models/cube"
		const Resource::TypeDescriptor* descriptor = Resource::FindResourceTypeById( typeId );
		if( descriptor != nullptr )
		{
			if( shared<Resource> resource = tryFindKey( RemoveTypeFolder( requestedKeyNoExt, descriptor->Folder ) ) )
				return resource;
		}
	}

	const std::string requestedNameNoExt = requestedPath.stem().string();
	for( const auto& [_, typedResource] : resourceMap )
	{
		if( typedResource == nullptr )
			continue;

		if( typedResource->GetName() == resourceIdString || ( !requestedNameNoExt.empty() && typedResource->GetName() == requestedNameNoExt ) )
		{
			return typedResource;
		}
	}

	return {};
}

std::vector<std::string> ResourceManager::GetResourceNamesByTypeId( u64 typeId ) const
{
	std::vector<std::string> names;

	auto mapIt = m_ResourceMaps.find( typeId );
	if( mapIt == m_ResourceMaps.end() )
		return names;

	for( const auto& [resourceKey, resource] : mapIt->second )
	{
		names.push_back( resourceKey );
	}

	std::sort( names.begin(), names.end() );
	return names;
}

std::string ResourceManager::Editor_AddFile( std::string_view filePath )
{
	const std::filesystem::path     path( filePath );
	const Resource::TypeDescriptor* descriptor = Resource::FindResourceTypeByExtension( ToLower( path.extension().string() ) );
	if( descriptor == nullptr )
		return "";

	const std::string folder      = Editor_FindFolder( filePath );
	std::string       resourceKey = BuildResourceKey( folder.empty() ? path.parent_path() : std::filesystem::path( folder ), path, descriptor->Folder );
	if( resourceKey.empty() )
	{
		resourceKey = path.stem().string();
	}

	Editor_RecordFile( descriptor->TypeId, folder, resourceKey, path.string() );
	ResourceMap& resourceMap = m_ResourceMaps[descriptor->TypeId];
	if( resourceMap.contains( resourceKey ) )
		return "";

	RegisterResource( descriptor->TypeId, resourceKey, descriptor->Create( std::string( filePath ) ) );
	return resourceKey;
}

std::string ResourceManager::Editor_FindFolder( std::string_view filePath ) const
{
	// Note: When a folder is inside another, uses the inner one
	std::string found;
	u64         fewestSteps = 0;
	for( const std::string& folder : GetFolders() )
	{
		std::error_code             ec;
		const std::filesystem::path relative = std::filesystem::relative( filePath, folder, ec );
		const u64                   steps    = static_cast<u64>( std::distance( relative.begin(), relative.end() ) );
		if( !ec && !relative.empty() && *relative.begin() != ".." && ( found.empty() || steps < fewestSteps ) )
		{
			found       = folder;
			fewestSteps = steps;
		}
	}
	return found;
}

bool ResourceManager::IsInTypeFolder( std::string_view filePath, const std::string& folder ) const
{
	const std::string folderPrefix = folder + "/";
	for( const std::string& root : GetFolders() )
	{
		if( std::filesystem::path( filePath ).lexically_relative( root ).generic_string().starts_with( folderPrefix ) )
			return true;
	}

	return false;
}

bool ResourceManager::WinsNameClash( const Resource::TypeDescriptor& descriptor, const std::string& resourceKey, const std::string& filePath ) const
{
	auto mapIt = m_ResourceMaps.find( descriptor.TypeId );
	if( mapIt == m_ResourceMaps.end() )
		return true;

	auto resourceIt = mapIt->second.find( resourceKey );
	if( resourceIt == mapIt->second.end() )
		return true;

	// Note: A file in its type's folder always wins. Otherwise the one from the later folder does
	const std::string existingPath( resourceIt->second->GetPath() );
	const bool        bExistingInFolder = IsInTypeFolder( existingPath, descriptor.Folder );
	const bool        bNewInFolder      = IsInTypeFolder( filePath, descriptor.Folder );
	if( bExistingInFolder == bNewInFolder )
		return true;

	GAIA_WARN( "ResourceManager: ignoring {}, {} uses the name {} from the {} folder",
	           bNewInFolder ? existingPath : filePath,
	           bNewInFolder ? filePath : existingPath,
	           resourceKey,
	           descriptor.Folder );
	return bNewInFolder;
}

void ResourceManager::RegisterResource( u64 typeId, const std::string& resourceKey, shared<Resource> resource )
{
	if( resource == nullptr || resourceKey.empty() )
		return;

	ResourceMap& resourceMap = m_ResourceMaps[typeId];
	resourceMap[resourceKey] = resource;
}

bool ResourceManager::Editor_SaveResourceAsType( u64 typeId, const shared<Resource>& resource, std::string_view fileName )
{
	const Resource::TypeDescriptor* descriptor = Resource::FindResourceTypeById( typeId );
	if( resource == nullptr || descriptor == nullptr || fileName.empty() || GetAppPath().empty() )
	{
		GAIA_ERROR( "ResourceManager: cannot save a resource without a resource, registered type, file name and app path" );
		return false;
	}

	const std::string     previousPath( resource->GetPath() );
	std::filesystem::path outputPath = std::filesystem::path( GetAppPath() ) / descriptor->Folder / std::string( fileName );

	std::error_code ec;
	std::filesystem::create_directories( outputPath.parent_path(), ec );

	if( !resource->Editor_SaveAs( outputPath.string() ) )
		return false;

	Editor_ReleaseResourceEntries( typeId, resource, previousPath );

	std::string resourceKey = BuildResourceKey( std::filesystem::path( GetAppPath() ), outputPath, descriptor->Folder );
	if( resourceKey.empty() )
		resourceKey = outputPath.stem().string();

	Editor_RecordFile( typeId, GetAppPath(), resourceKey, outputPath.string() );
	RegisterResource( typeId, resourceKey, resource );
	return true;
}

void ResourceManager::Editor_ReleaseResourceEntries( u64 typeId, const shared<Resource>& resource, std::string_view previousPath )
{
	auto mapIt = m_ResourceMaps.find( typeId );
	if( mapIt == m_ResourceMaps.end() || resource == nullptr )
		return;

	const std::string               extension  = std::filesystem::path( previousPath ).extension().string();
	const Resource::TypeDescriptor* descriptor = Resource::FindResourceTypeByExtension( extension );

	// Note: The previous file still exists, so its name stays as a resource that isn't loaded
	ResourceMap& resourceMap = mapIt->second;
	for( auto it = resourceMap.begin(); it != resourceMap.end(); )
	{
		if( it->second != resource )
		{
			++it;
		}
		else if( descriptor != nullptr )
		{
			it->second = descriptor->Create( previousPath );
			++it;
		}
		else
		{
			it = resourceMap.erase( it );
		}
	}
}

std::vector<ResourceFile> ResourceManager::Editor_GetFilesByTypeId( u64 typeId, std::string_view folder ) const
{
	std::vector<ResourceFile> files;
	for( const ResourceFile& file : m_Editor_Files )
	{
		if( file.typeId == typeId && file.folder == folder )
		{
			files.push_back( file );
		}
	}
	std::sort( files.begin(), files.end(), []( const ResourceFile& a, const ResourceFile& b ) { return a.name < b.name; } );
	return files;
}

std::string ResourceManager::Editor_FindFileByTypeId( u64 typeId, std::string_view resourceId, std::string_view folder ) const
{
	const Resource::TypeDescriptor* descriptor = Resource::FindResourceTypeById( typeId );
	if( descriptor == nullptr || resourceId.empty() )
		return "";

	std::filesystem::path requested( resourceId );
	requested.replace_extension();
	const std::string name = RemoveTypeFolder( requested.generic_string(), descriptor->Folder );

	// Note: Looks for the whole name first, and then only for the name of the file
	std::string byStem;
	for( const ResourceFile& file : Editor_GetFilesByTypeId( typeId, folder ) )
	{
		if( file.name == name )
			return file.path;

		if( byStem.empty() && std::filesystem::path( file.path ).stem() == requested.filename() )
		{
			byStem = file.path;
		}
	}
	return byStem;
}

void ResourceManager::Editor_RecordFile( u64 typeId, const std::string& folder, const std::string& name, const std::string& path )
{
	const bool bKnown = std::any_of( m_Editor_Files.begin(), m_Editor_Files.end(), [&]( const ResourceFile& file ) { return file.typeId == typeId && file.folder == folder && file.name == name && std::filesystem::path( file.path ).lexically_normal() == std::filesystem::path( path ).lexically_normal(); } );
	if( !bKnown )
	{
		m_Editor_Files.push_back( ResourceFile{ typeId, folder, name, path } );
	}
}
