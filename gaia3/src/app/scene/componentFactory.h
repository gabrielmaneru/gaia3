#pragma once

#include <app/scene/component.h>

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

class ComponentFactory
{
public:
	using CreateFunc = std::function<shared<Component>()>;

	static bool Register( std::string_view typeName, CreateFunc createFunc );

	static std::vector<std::string> Editor_GetRegisteredTypeNames();

	shared<Component> Create( std::string_view typeName ) const;

	void RegisterComponent( const shared<Component>& component );
	void UnregisterComponent( const shared<Component>& component );
	void Clear();

	template <typename T>
	static bool RegisterType();

	// Note: Also gives the components of types that derive from T
	template <typename T>
	std::vector<shared<T>> GetComponents();

private:
	static std::unordered_map<std::string, CreateFunc>& GetCreators();

	using WeakComponent = std::weak_ptr<Component>;
	std::unordered_map<u64, std::vector<WeakComponent>> m_ComponentsByType;
};

// Note: A base that isn't in the factory needs RTTI_DECLARE_DERIVED( TypeName, Component )
template <typename T>
const rtti::TypeInfo& FindBaseTypeInfo()
{
	if constexpr( std::is_same_v<typename T::Super, Component> )
	{
		return T::StaticTypeInfo();
	}
	else
	{
		return FindBaseTypeInfo<typename T::Super>();
	}
}

#define RTTI_DECLARE_COMP( TypeName, BaseType )                 \
public:                                                         \
	using DeclaredType = TypeName;                              \
	using Super        = BaseType;                              \
	static const ::rtti::TypeInfo& StaticTypeInfo();            \
	const ::rtti::TypeInfo&        GetTypeInfo() const override \
	{                                                           \
		return TypeName::StaticTypeInfo();                      \
	}                                                           \
	const ::rtti::TypeInfo& GetBaseTypeInfo() const override    \
	{                                                           \
		return FindBaseTypeInfo<TypeName>();                    \
	}                                                           \
                                                                \
private:

#define RTTI_DEFINE_COMP( TypeName, ... )                                             \
	RTTI_DEFINE_TYPE( TypeName, __VA_ARGS__ )                                         \
	namespace                                                                         \
	{                                                                                 \
	const bool g_##TypeName##Registered = ComponentFactory::RegisterType<TypeName>(); \
	}

template <typename T>
bool ComponentFactory::RegisterType()
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );
	return Register( T::StaticTypeInfo().Name, []() -> shared<Component> { return new_shared<T>(); } );
}

template <typename T>
std::vector<shared<T>> ComponentFactory::GetComponents()
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	std::vector<shared<T>> result;
	for( auto& [typeId, components] : m_ComponentsByType )
	{
		for( auto iter = components.begin(); iter != components.end(); )
		{
			shared<Component> component = iter->lock();
			if( component == nullptr )
			{
				iter = components.erase( iter );
				continue;
			}

			if( IsComponentOf<T>( *component ) )
			{
				result.push_back( std::static_pointer_cast<T>( component ) );
			}

			++iter;
		}
	}

	return result;
}
