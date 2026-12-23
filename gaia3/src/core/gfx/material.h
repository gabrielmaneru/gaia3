#pragma once

#include <core/gfx/renderer/rendererTypes.h>
#include <core/math/vector.h>
#include <core/model/materialData.h>
#include <core/system/resource.h>
#include <core/system/resourceRef.h>

#include <string>
#include <string_view>
#include <vector>

class Shader;
class Texture;

struct MaterialEntry
{
	MaterialEntry() = default;

	// Note: Names the shader and textures of the data, for the ResourceManager to find
	explicit MaterialEntry( MaterialData materialData );

	MaterialData         data;
	ResourceRef<Shader>  shader;
	ResourceRef<Texture> diffuseTexture;

	// Note: Its alpha, or its red channel for a gray mask. Null when it can't be found
	ResourceRef<Texture> opacityTexture;

	ResourceRef<Texture> normalTexture;

	ResourceRef<Texture> roughnessTexture;
	ResourceRef<Texture> metallicTexture;

	ResourceRef<Texture> emissiveTexture;

	void GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: Reports those that weren't found. False without its shader, a missing texture only warns
	bool CheckReferences( std::string_view owner ) const;

	bool IsAlphaTested() const { return !data.opacityTexture.empty(); }

	// Note: Split by how often each part changes, so a sorted pass binds a part only when it differs from the last.
	// The model matrix is the drawable's, set as u_Model by whoever draws it

	// Note: What every material drawn with the shader shares in a pass: camera, lights, draw mode and shadow. Makes it
	// the current program
	static void BindShader( const DrawContext& context, const Shader& shader );

	// Note: Its own values, textures and culling, into its shader once BindShader made it current
	void BindMaterial( const DrawContext& context ) const;

	// Note: For passes that only need the shape, like shadow and pick, one shader for every material with the pass's
	// own viewProjection
	static void BindSurfaceShader( const Shader& shader, const Matrix44& viewProjection );
	void        BindSurfaceMaterial( const DrawContext& context, const Shader& shader ) const;

	// Note: Both surface parts and context.model, for a pass drawn unsorted like pick
	void BindSurface( const DrawContext& context, const Matrix44& viewProjection, const Shader& shader ) const;
};

// Note: Named after its .mtl file, so material names in different libraries never clash
class Material : public Resource
{
	RTTI_DECLARE_RESOURCE( Material )
public:
	static constexpr const char* kDefaultName = "default";
	static constexpr const char* kErrorName   = "error";

	explicit Material( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: The first one for an empty name
	const MaterialEntry* FindEntry( std::string_view materialName ) const;

	const std::vector<MaterialEntry>& GetEntries() const { return m_Entries; }

	// Note: Replaces the one with its name, its references already found. Models drawing with it keep their pointers
	bool Editor_UpdateEntry( MaterialEntry updated );

	bool Editor_SaveEntries() const;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

private:
	std::vector<MaterialEntry> m_Entries;
};
