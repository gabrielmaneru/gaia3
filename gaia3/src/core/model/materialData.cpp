#include "materialData.h"

#include <math.h>

float MaterialData::GetRoughness() const
{
	if( roughness >= 0.0f )
		return roughness;

	if( !roughnessTexture.empty() )
		return 1.0f;

	// Note: The usual conversion from a Blinn-Phong exponent to a GGX roughness
	if( shininess > 0.0f )
		return sqrtf( 2.0f / ( shininess + 2.0f ) );

	return 0.5f;
}

float MaterialData::GetMetallic() const
{
	if( metallic >= 0.0f )
		return metallic;

	return metallicTexture.empty() ? 0.0f : 1.0f;
}

Color MaterialData::GetEmissiveColor() const
{
	if( emissiveColor.has_value() )
		return *emissiveColor;

	return emissiveTexture.empty() ? Color::V_Black : Color::V_White;
}
