#include "component.h"

#include <app/editor/inspector.h>

void Component::Editor_DrawInspector()
{
	const rtti::TypeInfo& typeInfo = GetTypeInfo();
	for( size_t i = 0; i < typeInfo.PropertyCount; ++i )
	{
		const rtti::PropertyInfo& property = typeInfo.Properties[i];
		if( Inspector::EditProperty( this, property ) )
		{
			Editor_OnPropertyChanged( property.Name );
		}
	}
}
