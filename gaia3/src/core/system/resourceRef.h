#pragma once

#include <core/system/resource.h>
#include <core/system/type_id.h>
#include <core/system/types.h>

#include <string>
#include <string_view>

// The name of a resource, and the resource itself once ResourceManager::Resolve finds it
class ResourceRefBase
{
public:
	const std::string& GetName() const { return m_Name; }
	u64                GetResourceTypeId() const { return m_ResourceTypeId; }

	void SetName( std::string_view name )
	{
		m_Name = name;
		Release();
	}

	// Note: Used when the resource can't be found. It is empty when there is none, and isn't saved
	const std::string& GetFallbackName() const { return m_FallbackName; }
	bool               UsesFallback() const { return m_bUsesFallback; }

	// Note: Keeps the name
	void Release()
	{
		m_Resource.reset();
		m_bUsesFallback = false;
	}

protected:
	ResourceRefBase( u64 resourceTypeId, std::string_view name, std::string_view fallbackName )
	    : m_Name( name ), m_FallbackName( fallbackName ), m_ResourceTypeId( resourceTypeId )
	{
	}

	std::string      m_Name;
	std::string      m_FallbackName;
	u64              m_ResourceTypeId = 0;
	shared<Resource> m_Resource;
	bool             m_bUsesFallback = false;

	friend class ResourceManager;
};

// Note: Saved only as the name of the resource
template <typename TResource>
class ResourceRef : public ResourceRefBase
{
public:
	using ResourceType = TResource;

	explicit ResourceRef( std::string_view name = "", std::string_view fallbackName = "" )
	    : ResourceRefBase( GetTypeId<TResource>(), name, fallbackName )
	{
	}

	shared<TResource> Get() const { return std::static_pointer_cast<TResource>( m_Resource ); }

	// Note: Doesn't share ownership, for what draws every frame
	TResource* GetPointer() const { return static_cast<TResource*>( m_Resource.get() ); }

	// Note: For a resource that isn't found by name
	void Set( const shared<TResource>& resource )
	{
		SetName( resource != nullptr ? resource->GetName() : "" );
		m_Resource = resource;
	}
};
