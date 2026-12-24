#include "labEntities.h"

#include <app/app.h>
#include <app/components/modelComponent.h>
#include <app/components/physicsComponent.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/physics/physicsActor.h>
#include <core/utils/color.h>

namespace
{
// Note: The size of the model assets, which is also the default size of the shapes of a PhysicsComponent
constexpr float kModelRadius = 0.5f;
constexpr float kModelHeight = 2.0f;

bool IsAsleep( const Entity& entity )
{
	return entity.GetActor()->GetBody().IsAsleep();
}

const char* GetMaterial( const Entity& entity, LabTint tint )
{
	switch( tint )
	{
	case LabTint::Orange:
		return "lab_touching";
	case LabTint::Red:
		return "lab_red";
	case LabTint::Green:
		return "lab_green";
	case LabTint::None:
		break;
	}
	if( entity.GetComponent<PhysicsComponent>()->GetBodyType() == BodyType::Static )
		return "lab_static";

	// Note: Two colors in turns, or a stack of boxes would look like a single one
	const bool bSecond = entity.GetId() % 2 == 1;
	if( IsAsleep( entity ) )
		return bSecond ? "lab_sleeping_second" : "lab_sleeping";

	return bSecond ? "lab_moving_second" : "lab_moving";
}

Entity& AddEntity( const char* modelName, const RigidTransform& pose, BodyType type )
{
	Entity& entity = *App::GetSession().GetCurrentLevel()->CreateEntity( modelName );
	entity.SetTransform( ScaledTransform( pose, Vec3::V_One ) );

	const shared<ModelComponent> model = entity.AddComponent<ModelComponent>();
	model->SetModel( modelName );
	model->SetMaterialOverride( type != BodyType::Static ? "lab_moving" : "lab_static" );

	entity.AddComponent<PhysicsComponent>()->SetBodyType( type );
	return entity;
}

void SetModelSize( Entity& entity, float size )
{
	const Model* model = entity.GetComponent<ModelComponent>()->GetModel();
	if( model == nullptr )
		return;

	const Vec3 modelSize = model->GetBounds().GetSize();
	entity.SetScale( Vec3::V_One * Scalar( size / Max( modelSize.x, Max( modelSize.y, modelSize.z ) ) ) );
}

void ShowModel( Entity& entity, bool bVisible, LabTint tint )
{
	ModelComponent* model = entity.GetComponent<ModelComponent>();
	if( model == nullptr )
		return;

	model->SetVisible( bVisible );

	const char* material = GetMaterial( entity, tint );
	if( model->GetMaterialOverride() != material )
	{
		model->SetMaterialOverride( material );
	}
}
} // namespace

Entity& AddLabBox( const Vec3& size, const RigidTransform& pose, BodyType type )
{
	Entity& entity = AddEntity( "cube", pose, type );
	entity.GetComponent<PhysicsComponent>()->Editor_SetBox( Vec3::V_One );
	entity.SetScale( size );
	return entity;
}

Entity& AddLabSphere( float radius, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "sphere", pose, BodyType::Dynamic );
	entity.GetComponent<PhysicsComponent>()->Editor_SetSphere( kModelRadius );
	entity.SetScale( Vec3::V_One * Scalar( radius / kModelRadius ) );
	return entity;
}

Entity& AddLabCylinder( float radius, float height, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "cylinder", pose, BodyType::Dynamic );
	entity.GetComponent<PhysicsComponent>()->Editor_SetCylinder( kModelRadius, kModelHeight );
	entity.SetScale( Vec3( radius / kModelRadius, height / kModelHeight, radius / kModelRadius ) );
	return entity;
}

Entity& AddLabCapsule( float radius, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "capsule", pose, BodyType::Dynamic );
	entity.GetComponent<PhysicsComponent>()->Editor_SetCapsule( kModelRadius, kModelHeight );
	entity.SetScale( Vec3::V_One * Scalar( radius / kModelRadius ) );
	return entity;
}

Entity& AddLabShape( ColliderType type, float size, const RigidTransform& pose )
{
	if( type == ColliderType::Sphere )
		return AddLabSphere( 0.6f * size, pose );
	if( type == ColliderType::Capsule )
		return AddLabCapsule( 0.45f * size, pose );
	if( type == ColliderType::Cylinder )
		return AddLabCylinder( 0.45f * size, 1.2f * size, pose );

	return AddLabBox( Vec3( 1.4f, 1.0f, 1.2f ) * Scalar( size ), pose );
}

Entity& AddLabModel( const char* modelName, const char* colliderName, float size, const RigidTransform& pose )
{
	Entity& entity = AddEntity( modelName, pose, BodyType::Dynamic );
	SetModelSize( entity, size );
	entity.GetComponent<PhysicsComponent>()->Editor_SetCompound( colliderName );
	return entity;
}

Entity& AddLabMesh( const char* modelName, float size, const RigidTransform& pose )
{
	Entity& entity = AddEntity( modelName, pose, BodyType::Static );
	SetModelSize( entity, size );
	entity.GetComponent<PhysicsComponent>()->Editor_SetMesh();
	return entity;
}

Entity& AddLabCompound( const char* name, const RigidTransform& pose )
{
	Entity& entity = AddEntity( name, pose, BodyType::Dynamic );
	entity.GetComponent<PhysicsComponent>()->Editor_SetCompound( name );
	return entity;
}

Entity& AddLabRagdoll( const RigidTransform& pose )
{
	constexpr float kMass = 74.0f;

	Entity& entity = AddLabCompound( "humanoid", pose );
	entity.GetComponent<PhysicsComponent>()->SetMass( kMass );
	return entity;
}

void DrawLabEntity( Entity& entity, LabLook look, LabTint tint )
{
	const PhysicsComponent& physics = *entity.GetComponent<PhysicsComponent>();
	const bool              bMesh   = physics.GetColliderType() == ColliderType::Mesh;
	const bool              bModel  = entity.GetComponent<ModelComponent>() != nullptr;
	ShowModel( entity, bMesh || look != LabLook::Wireframe, tint );
	if( bMesh || ( bModel && look == LabLook::Models ) )
		return;

	// Note: The floor and walls don't need lines over their models
	const bool bStatic    = physics.GetBodyType() == BodyType::Static;
	const bool bOverModel = bModel && look == LabLook::WireframeOverModels;
	if( bOverModel && bStatic )
		return;

	const Color* color = IsAsleep( entity ) ? &Color::V_SteelBlue : &Color::V_LightBlue;
	if( bOverModel )
	{
		// Note: The other colors are nearly the same as the model's
		color = &Color::V_Black;
	}
	else if( tint == LabTint::Orange )
	{
		color = &Color::V_Orange;
	}
	else if( tint == LabTint::Red )
	{
		color = &Color::V_Red;
	}
	else if( tint == LabTint::Green )
	{
		color = &Color::V_Green;
	}
	else if( bStatic )
	{
		color = &Color::V_Gray;
	}

	// Note: Uses the pose that the model is drawn with, as the bodies can be one step ahead
	entity.GetActor()->Editor_DebugDraw( *color );
}
