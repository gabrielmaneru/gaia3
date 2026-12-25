#include "resourceManager.h"

#include <core/system/log.h>
#include <core/system/resourceRef.h>
#include <core/utils/text.h>

#include <algorithm>
#include <filesystem>
#include <iterator>

namespace
{
// How well a request fits a resource, from worst to best
enum class NameMatch
{
	None,
	File,
	Path,
	Name
};

// Note: A request can be the name of the resource, or have the folders of its file, with or without the extension
NameMatch GetNameMatch( std::string_view name, std::string_view filePath, std::string_view request )
{
	if( name == request )
		return NameMatch::Name;

	const std::filesystem::path requested( request );
	std::filesystem::path       file( filePath );
	if( requested.has_parent_path() )
	{
		const std::string end = "/" + requested.generic_string();
		if( file.generic_string().ends_with( end ) || file.replace_extension().generic_string().ends_with( end ) )
			return NameMatch::Path;
	}
	return name == requested.filename().string() || name == requested.stem().string() ? NameMatch::File : NameMatch::None;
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

		// Note: Sorted, so with a repeated name it is always the same file that keeps it
		std::vector<std::filesystem::path> filePaths;
		for( const std::filesystem::directory_entry& entry :
		     std::filesystem::recursive_directory_iterator( root, std::filesystem::directory_options::skip_permission_denied ) )
		{
			if( entry.is_regular_file() )
			{
				filePaths.push_back( entry.path() );
			}
		}
		std::sort( filePaths.begin(), filePaths.end() );

		u64 resourceCount = 0;
		for( const std::filesystem::path& filePath : filePaths )
		{
			std::string                     fileExtension = ToLower( filePath.extension().string() );
			const Resource::TypeDescriptor* descriptor    = Resource::FindResourceTypeByExtension( fileExtension );
			if( descriptor == nullptr )
				continue;

			RegisterResource( descriptor->TypeId, AddFile( descriptor->TypeId, rootPath, filePath.string() ), descriptor->Create( filePath.string() ) );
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
	m_Files.clear();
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
	const auto typeIt = m_ResourceMaps.find( typeId );
	if( typeIt == m_ResourceMaps.end() )
		return {};

	const ResourceMap& resourceMap = typeIt->second;
	const auto         sameName    = resourceMap.find( std::string( resourceId ) );
	if( sameName != resourceMap.end() )
		return sameName->second;

	// Note: With several as good, the shortest name wins, as it is the one that isn't repeated
	shared<Resource> best;
	std::string_view bestName;
	NameMatch        bestMatch = NameMatch::None;
	for( const auto& [name, resource] : resourceMap )
	{
		const NameMatch match = GetNameMatch( name, resource->GetPath(), resourceId );
		if( match > bestMatch || ( match == bestMatch && match != NameMatch::None && name.size() < bestName.size() ) )
		{
			best      = resource;
			bestName  = name;
			bestMatch = match;
		}
	}
	return best;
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

	const std::string name = AddFile( descriptor->TypeId, Editor_FindFolder( filePath ), path.string() );
	if( m_ResourceMaps[descriptor->TypeId].contains( name ) )
		return "";

	RegisterResource( descriptor->TypeId, name, descriptor->Create( std::string( filePath ) ) );
	return name;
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

std::string ResourceManager::AddFile( u64 typeId, const std::string& folder, const std::string& path )
{
	const std::filesystem::path file = std::filesystem::path( path ).lexically_normal();
	ResourceFile                added{ typeId, folder, file.stem().string(), path };
	for( const ResourceFile& other : m_Files )
	{
		if( other.typeId != typeId || other.folder != folder )
			continue;

		if( std::filesystem::path( other.path ).lexically_normal() == file )
			return other.name;

		if( other.name == file.stem().string() )
		{
			added.name = folder.empty() ? file.generic_string() : file.lexically_relative( std::filesystem::path( folder ).lexically_normal() ).generic_string();
			GAIA_WARN( "ResourceManager: {} already has the name {}, so {} is found by its path", other.path, other.name, added.name );
		}
	}
	m_Files.push_back( added );
	return added.name;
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
	std::filesystem::path outputPath = Editor_GetSavePathByTypeId( typeId, fileName, GetAppPath(), "" );

	std::error_code ec;
	std::filesystem::create_directories( outputPath.parent_path(), ec );

	if( !resource->Editor_SaveAs( outputPath.string() ) )
		return false;

	Editor_ReleaseResourceEntries( typeId, resource, previousPath );

	RegisterResource( typeId, AddFile( typeId, GetAppPath(), outputPath.string() ), resource );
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
	for( const ResourceFile& file : m_Files )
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
	if( resourceId.empty() )
		return "";

	ResourceFile best;
	NameMatch    bestMatch = NameMatch::None;
	for( const ResourceFile& file : Editor_GetFilesByTypeId( typeId, folder ) )
	{
		const NameMatch match = GetNameMatch( file.name, file.path, resourceId );
		if( match > bestMatch || ( match == bestMatch && match != NameMatch::None && file.name.size() < best.name.size() ) )
		{
			best      = file;
			bestMatch = match;
		}
	}
	return best.path;
}

std::string ResourceManager::Editor_GetSavePathByTypeId( u64 typeId, std::string_view fileName, std::string_view folder, std::string_view nextTo ) const
{
	const std::filesystem::path root( folder );
	const std::filesystem::path name( fileName );
	if( name.has_parent_path() )
		return ( root / name ).string();

	// Note: A file with that name is replaced where it is, or there would be two
	for( const ResourceFile& file : Editor_GetFilesByTypeId( typeId, folder ) )
	{
		if( std::filesystem::path( file.path ).filename() == name )
			return file.path;
	}

	const std::string typeFolder = Resource::FindResourceTypeById( typeId )->Folder;
	if( nextTo.empty() || Editor_FindFolder( nextTo ) != folder )
		return ( root / typeFolder / name ).string();

	// Note: Next to a file that is in the folder of its type is in the folder of this type
	const std::filesystem::path     other( nextTo );
	const Resource::TypeDescriptor* otherType = Resource::FindResourceTypeByExtension( ToLower( other.extension().string() ) );
	const bool                      bShared   = otherType != nullptr && other.parent_path().lexically_normal() == ( root / otherType->Folder ).lexically_normal();
	return ( ( bShared ? root / typeFolder : other.parent_path() ) / name ).string();
}
