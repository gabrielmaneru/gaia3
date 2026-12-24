#pragma once

#include <core/utils/color.h>

#include <optional>
#include <string>

// A material as in a .mtl file or a model. It only has the names of its shader and textures
struct MaterialData
{
	std::string name;
	Color       diffuseColor = Color::V_White;
	std::string diffuseTexture;

	// Note: From a map_d line. With one, the material is cut out by it
	std::string opacityTexture;

	// Note: From a map_Bump, bump or norm line
	std::string normalTexture;

	// Note: Negative without a Pr or Pm line, see GetRoughness and GetMetallic
	float       roughness = -1.0f;
	float       metallic  = -1.0f;
	float       shininess = 0.0f;
	std::string roughnessTexture;
	std::string metallicTexture;

	// Note: Empty without a Ke line, see GetEmissiveColor
	std::optional<Color> emissiveColor;
	std::string          emissiveTexture;

	std::string shader = "default";

	// Note: Only in gaia3. Both sides are drawn, and each one is lit on its own
	bool bTwoSided = false;

	// Note: The value of Pr or Pm. Without it, 1 when there is a texture, and else the roughness comes from Ns
	float GetRoughness() const;
	float GetMetallic() const;
	Color GetEmissiveColor() const;
};
