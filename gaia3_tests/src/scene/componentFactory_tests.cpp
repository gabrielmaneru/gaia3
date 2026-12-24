#include <gtest/gtest.h>

#include "testComponents.h"
#include "testHelpers.h"

#include <app/scene/level.h>
#include <core/utils/containers.h>

#include <string>
#include <vector>

TEST( ComponentFactoryTests, CreatesRegisteredTypesByName )
{
	ComponentFactory factory;

	shared<Component> component = factory.Create( "HealthComponent" );

	ASSERT_NE( component, nullptr );
	EXPECT_EQ( component->GetTypeInfo().TypeId, HealthComponent::StaticTypeInfo().TypeId );
}

TEST( ComponentFactoryTests, UnknownTypesAreNotCreated )
{
	ComponentFactory factory;

	EXPECT_EQ( factory.Create( "NoSuchComponent" ), nullptr );
}

TEST( ComponentFactoryTests, GetComponentsReturnsOnlyTheRequestedType )
{
	ComponentFactory factory;

	shared<Component> healthA = new_shared<HealthComponent>();
	shared<Component> healthB = new_shared<HealthComponent>();
	shared<Component> armor   = new_shared<ArmorComponent>();
	factory.RegisterComponent( healthA );
	factory.RegisterComponent( healthB );
	factory.RegisterComponent( armor );

	EXPECT_EQ( factory.GetComponents<HealthComponent>().size(), 2u );
	EXPECT_EQ( factory.GetComponents<ArmorComponent>().size(), 1u );
}

TEST( ComponentFactoryTests, GetComponentsAlsoFindsDerivedTypes )
{
	ComponentFactory factory;

	shared<Component> potion = new_shared<PotionComponent>();
	shared<Component> strong = new_shared<StrongPotionComponent>();
	shared<Component> armor  = new_shared<ArmorComponent>();
	factory.RegisterComponent( potion );
	factory.RegisterComponent( strong );
	factory.RegisterComponent( armor );

	EXPECT_EQ( factory.GetComponents<ItemComponent>().size(), 2u );
	EXPECT_EQ( factory.GetComponents<PotionComponent>().size(), 2u );
	EXPECT_EQ( factory.GetComponents<StrongPotionComponent>().size(), 1u );
}

TEST( ComponentFactoryTests, OnlyWholeTypesCanBeCreated )
{
	const std::vector<std::string> names = ComponentFactory::Editor_GetRegisteredTypeNames();
	EXPECT_TRUE( Contains( names, std::string( "PotionComponent" ) ) );
	EXPECT_FALSE( Contains( names, std::string( "ItemComponent" ) ) );
}

TEST( ComponentFactoryTests, ComponentsSaveWhatTheirBasesHave )
{
	StrongPotionComponent potion;
	potion.m_Weight   = 3;
	potion.m_Amount   = 1.5f;
	potion.m_Strength = 8;

	Json::Value json;
	ASSERT_TRUE( rtti::SerializeObject( &potion, potion.GetTypeInfo(), json ) );
	EXPECT_EQ( json.size(), 3u );

	StrongPotionComponent loaded;
	ASSERT_TRUE( rtti::DeserializeObject( &loaded, loaded.GetTypeInfo(), json ) );
	EXPECT_EQ( loaded.m_Weight, 3 );
	EXPECT_EQ( loaded.m_Amount, 1.5f );
	EXPECT_EQ( loaded.m_Strength, 8 );
}

TEST( ComponentFactoryTests, GetComponentsIsEmptyForUnusedTypes )
{
	ComponentFactory factory;

	EXPECT_TRUE( factory.GetComponents<HealthComponent>().empty() );
}

TEST( ComponentFactoryTests, RegisterAndUnregisterIgnoreNull )
{
	ComponentFactory factory;

	factory.RegisterComponent( nullptr );
	factory.UnregisterComponent( nullptr );

	EXPECT_TRUE( factory.GetComponents<HealthComponent>().empty() );
}

TEST( ComponentFactoryTests, UnregisterRemovesOnlyThatComponent )
{
	ComponentFactory factory;

	shared<Component> first  = new_shared<HealthComponent>();
	shared<Component> second = new_shared<HealthComponent>();
	factory.RegisterComponent( first );
	factory.RegisterComponent( second );

	factory.UnregisterComponent( first );

	std::vector<shared<HealthComponent>> components = factory.GetComponents<HealthComponent>();
	ASSERT_EQ( components.size(), 1u );
	EXPECT_EQ( components[0], second );
}

TEST( ComponentFactoryTests, DestroyedComponentsAreNotReturned )
{
	ComponentFactory factory;

	shared<Component> kept      = new_shared<HealthComponent>();
	shared<Component> destroyed = new_shared<HealthComponent>();
	factory.RegisterComponent( kept );
	factory.RegisterComponent( destroyed );

	destroyed.reset();

	std::vector<shared<HealthComponent>> components = factory.GetComponents<HealthComponent>();
	ASSERT_EQ( components.size(), 1u );
	EXPECT_EQ( components[0], kept );
}

TEST( ComponentFactoryTests, ClearForgetsComponentsButNotCreators )
{
	ComponentFactory factory;

	shared<Component> component = new_shared<HealthComponent>();
	factory.RegisterComponent( component );

	factory.Clear();

	EXPECT_TRUE( factory.GetComponents<HealthComponent>().empty() );
	EXPECT_NE( factory.Create( "HealthComponent" ), nullptr );
}

TEST( ComponentFactoryTests, TheBaseOfAComponentIsTheTypeRightBelowComponent )
{
	EXPECT_STREQ( HealthComponent().GetBaseTypeInfo().Name, "HealthComponent" );
	EXPECT_STREQ( PotionComponent().GetBaseTypeInfo().Name, "ItemComponent" );
	EXPECT_STREQ( StrongPotionComponent().GetBaseTypeInfo().Name, "ItemComponent" );
	EXPECT_STREQ( PoisonComponent().GetBaseTypeInfo().Name, "ItemComponent" );
}

// Note: The type that blocks can be a base, a derived type, or another type with the same base
TEST( ComponentFactoryTests, AnyTypeOfABaseBlocksTheOthers )
{
	const std::vector<std::string> names = { "PotionComponent", "StrongPotionComponent", "PoisonComponent" };
	LogCapture                     log;
	Level                          level;
	Entity*                        entity = level.CreateEntity( "Bag" );
	entity->AddComponent<HealthComponent>();
	for( const std::string& first : names )
	{
		Component* component = entity->Editor_AddComponentByName( first );
		ASSERT_NE( component, nullptr );
		for( const std::string& second : names )
		{
			EXPECT_FALSE( entity->Editor_CanAddComponent( second ) ) << first << " " << second;
			EXPECT_EQ( entity->Editor_AddComponentByName( second ), nullptr ) << first << " " << second;
		}
		EXPECT_EQ( entity->GetComponents().size(), 2u );
		ASSERT_TRUE( entity->RemoveComponent( component ) );
	}
}
