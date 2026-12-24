#pragma once

#include <core/physics/colliderData.h>
#include <core/system/resource.h>

#include <string>
#include <string_view>

// A .collider file: the bodies of a collider, with their shapes and joints
class ColliderAsset : public Resource
{
	RTTI_DECLARE_RESOURCE( ColliderAsset )
public:
	explicit ColliderAsset( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Returns false when the file isn't valid, for example when a hull isn't closed or convex. The log says why
	static bool ReadFile( std::string_view path, ColliderData& outData );

	// Note: The same, from the text of a file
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
