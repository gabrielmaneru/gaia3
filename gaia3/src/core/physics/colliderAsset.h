#pragma once

#include <core/physics/colliderData.h>
#include <core/system/resource.h>

#include <string>
#include <string_view>

// The bodies of a collider made for physics, with their shapes and joints, from a .collider
class ColliderAsset : public Resource
{
	RTTI_DECLARE_RESOURCE( ColliderAsset )
public:
	explicit ColliderAsset( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: False when it isn't valid, like with a shape that isn't a closed convex solid, and the log says why
	static bool ReadFile( std::string_view path, ColliderData& outData );

	// Note: What is in the file
	static bool ReadText( const std::string& text, ColliderData& outData );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	const ColliderData& GetData() const { return m_Data; }

	static bool        Editor_WriteFile( std::string_view path, const ColliderData& data );
	static std::string Editor_WriteText( const ColliderData& data );
	bool               Editor_SaveAsInternal( std::string_view path ) override;

private:
	ColliderData m_Data;
};
