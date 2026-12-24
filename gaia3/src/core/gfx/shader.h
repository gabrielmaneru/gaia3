#pragma once

#include <core/math/matrix.h>
#include <core/system/resource.h>
#include <core/system/resourceRef.h>
#include <core/utils/color.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

// Code that .glsl files add with an #include line
class ShaderInclude : public Resource
{
	RTTI_DECLARE_RESOURCE( ShaderInclude )
public:
	explicit ShaderInclude( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	const std::string&                             GetSource() const { return m_Source; }
	const std::vector<ResourceRef<ShaderInclude>>& GetIncludes() const { return m_Includes; }

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;

private:
	std::string                             m_Source;
	std::vector<ResourceRef<ShaderInclude>> m_Includes;
};

class Shader : public Resource
{
	RTTI_DECLARE_RESOURCE( Shader )
public:
	using IncludeReaderFn = std::function<bool( std::string_view includeName, std::string& outSource )>;

	explicit Shader( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Each stage starts after a #type vertex or #type fragment line
	static bool SplitStages( std::string_view source, std::string& outVertex, std::string& outFragment );

	// Note: Each file is only added once. The #line lines make errors point to the right file, where 0 is source
	static bool ResolveIncludes( std::string_view source, const IncludeReaderFn& readIncludeFn, std::string& outSource, std::vector<std::string>& outSourceNames );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	void Use() const;

	// Note: Uniforms that the shader doesn't have are ignored
	void SetInt( const char* name, int value ) const;
	void SetUInt( const char* name, u32 value ) const;
	void SetFloat( const char* name, float value ) const;
	void SetVec3( const char* name, const Vec3& value ) const;

	void SetColorRGB( const char* name, const Color& value ) const;
	void SetColorRGBA( const char* name, const Color& value ) const;

	void SetMatrix44( const char* name, const Matrix44& value ) const;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

private:
	u32 m_Program = 0;

	// Note: Found by name like any resource, so an app can replace them
	std::vector<ResourceRef<ShaderInclude>> m_Includes;

	// Note: The code before its includes are added, only kept until it is linked
	std::string m_VertexSource;
	std::string m_FragmentSource;
};
