#pragma once

#include <core/system/rtti.h>
#include <core/system/type_id.h>

#include <string>
#include <string_view>
#include <vector>

enum class ResourceState
{
	NotLoaded,
	Loading,
	Loaded,
	New
};

class ResourceRefBase;

class Resource
{
	Resource( const Resource& ) = delete;

public:
	Resource( std::string_view path, ResourceState state = ResourceState::NotLoaded );
	virtual ~Resource() = default;

	// Note: Doesn't find its references, as only the ResourceManager can. So it is only for resources without any
	bool Load();

	bool Unload();
	bool Editor_SaveAs( std::string_view path );

	ResourceState GetState() const { return m_State; }
	bool          IsLoaded() const { return m_State == ResourceState::Loaded; }
	bool          IsNew() const { return m_State == ResourceState::New; }

	std::string_view GetName() const { return m_Name; }
	std::string_view GetPath() const { return m_Path; }
	void             SetPath( std::string_view path );

	struct TypeDescriptor
	{
		using CreateFunc = shared<Resource> ( * )( std::string_view );
		u64                      TypeId;
		std::string              Folder;
		std::vector<std::string> Extensions;
		CreateFunc               Create;
		bool                     IsValid() const { return TypeId != 0 && !Folder.empty() && Create != nullptr && !Extensions.empty(); }
	};
	static const TypeDescriptor* FindResourceTypeByExtension( std::string_view extension );
	static const TypeDescriptor* FindResourceTypeById( u64 typeId );
	static bool                  RegisterResourceType( const TypeDescriptor& descriptor );

protected:
	// Note: Reads its file and names its references. The ResourceManager then finds them, and calls LinkInternal
	virtual bool LoadInternal() { return true; }

	// Note: The other resources it needs. The ResourceManager fills them, so they can't move in memory until it is linked
	virtual void GetReferences( std::vector<ResourceRefBase*>& outReferences ) {}

	// Note: Uses its references. A reference is null when it wasn't found, and the resource decides whether it works without it. A reference that
	// also needs this resource is still loading
	virtual bool LinkInternal() { return true; }

	virtual bool UnloadInternal() { return true; }
	virtual bool Editor_SaveAsInternal( std::string_view path ) { return true; }

	ResourceState m_State = ResourceState::NotLoaded;
	std::string   m_Name;
	std::string   m_Path;

private:
	bool Read();
	bool Link();
	bool FailLoad();
	void ReleaseReferences();

	static std::vector<Resource::TypeDescriptor>& GetTypeDescriptorsRef();

	friend class ResourceManager;
};

#define RTTI_DECLARE_RESOURCE( ... ) RTTI_DECLARE_TYPE( __VA_ARGS__ )

// Note: The folder of the type isn't part of the names of the resources
#define RTTI_RESOURCE_FOLDER( Folder ) Folder

#define RTTI_RESOURCE_EXTENSIONS( ... ) __VA_ARGS__

#define RTTI_DEFINE_RESOURCE( TypeName, Folder, Extensions, ... )                                                 \
	RTTI_DEFINE_TYPE( TypeName, __VA_ARGS__ )                                                                     \
	namespace                                                                                                     \
	{                                                                                                             \
	shared<Resource> Create##TypeName##Resource( std::string_view path )                                          \
	{                                                                                                             \
		return new_shared<TypeName>( path, ResourceState::NotLoaded );                                            \
	}                                                                                                             \
	const bool s_##TypeName##ResourceRegistered = Resource::RegisterResourceType(                                 \
	    Resource::TypeDescriptor{ GetTypeId<TypeName>(), Folder, { Extensions }, &Create##TypeName##Resource } ); \
	}
