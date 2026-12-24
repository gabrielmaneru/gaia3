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

	// Note: Takes the names of the shader and textures from the data, for the ResourceManager to find
	explicit MaterialEntry( MaterialData materialData );

	MaterialData         data;
	ResourceRef<Shader>  shader;
	ResourceRef<Texture> diffuseTexture;

	// Note: Uses its alpha, or its red channel when the mask is gray. Null when it can't be found
	ResourceRef<Texture> opacityTexture;

	ResourceRef<Texture> normalTexture;

	ResourceRef<Texture> roughnessTexture;
	ResourceRef<Texture> metallicTexture;

	ResourceRef<Texture> emissiveTexture;

	void GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: Logs the references that weren't found. Returns false only when the shader is missing
	bool CheckReferences( std::string_view owner ) const;

	bool IsAlphaTested() const { return !data.opacityTexture.empty(); }

	// Note: Binding is split in parts by how often they change, so a sorted pass only binds what is different from the last drawable. The
	// drawable sets its own u_Model

	// Note: What every material with this shader shares in a pass: the camera, the lights, the draw mode and the shadow. Makes the shader
	// current
	static void BindShader( const DrawContext& context, const Shader& shader );

	// Note: The material's own values, textures and culling. The shader has to be current
	void BindMaterial( const DrawContext& context ) const;

	// Note: For passes that only need the shape, like shadow and pick, which use one shader for every material and their own viewProjection
	static void BindSurfaceShader( const Shader& shader, const Matrix44& viewProjection );
	void        BindSurfaceMaterial( const DrawContext& context, const Shader& shader ) const;

	// Note: Binds both surface parts and context.model, for a pass that isn't sorted, like pick
	void BindSurface( const DrawContext& context, const Matrix44& viewProjection, const Shader& shader ) const;
};

// A library of materials, named after its .mtl file, so two libraries can use the same material name
class Material : public Resource
{
	RTTI_DECLARE_RESOURCE( Material )
public:
	static constexpr const char* kDefaultName = "default";
	static constexpr const char* kErrorName   = "error";

	explicit Material( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: An empty name gives the first material
	const MaterialEntry* FindEntry( std::string_view materialName ) const;

	const std::vector<MaterialEntry>& GetEntries() const { return m_Entries; }

	// Note: Replaces the material with the same name. Its references have to be found already. Models that use it keep their pointers
	bool Editor_UpdateEntry( MaterialEntry updated );

	bool Editor_SaveEntries() const;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

private:
	std::vector<MaterialEntry> m_Entries;
};
