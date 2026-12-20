#include "labEntities.h"

#include <components/modelComponent.h>
#include <components/physicsComponent.h>
#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <gfx/color.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <scene/level.h>

namespace
{
// Note: What the model assets measure, as a PhysicsComponent's shapes do by default
constexpr float kModelRadius = 0.5f;
constexpr float kModelHeight = 2.0f;

bool IsAsleep( const Entity& entity )
{
	return entity.GetActor()->GetBody().IsAsleep();
}

const char* GetMaterial( const Entity& entity, bool bTouched )
{
	if( bTouched )
		return "lab_touching";
	if( entity.GetComponent<PhysicsComponent>()->GetBodyType() == BodyType::Static )
		return "lab_static";

	return IsAsleep( entity ) ? "lab_sleeping" : "lab_moving";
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

void ShowModel( Entity& entity, bool bVisible, bool bTouched )
{
	ModelComponent* model = entity.GetComponent<ModelComponent>();
	if( model == nullptr )
		return;

	model->SetVisible( bVisible );

	const char* material = GetMaterial( entity, bTouched );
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
	entity.GetComponent<PhysicsComponent>()->Editor_SetMesh( modelName );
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

void DrawLabEntity( Entity& entity, bool bWireframe, bool bTouched )
{
	const PhysicsComponent& physics = *entity.GetComponent<PhysicsComponent>();
	const bool              bMesh   = physics.GetColliderType() == ColliderType::Mesh;
	const bool              bModel  = entity.GetComponent<ModelComponent>() != nullptr;
	ShowModel( entity, bMesh || !bWireframe, bTouched );
	if( bMesh || ( bModel && !bWireframe ) )
		return;

	const bool   bStatic = physics.GetBodyType() == BodyType::Static;
	const Color& moving  = IsAsleep( entity ) ? Color::V_SteelBlue : Color::V_LightBlue;
	const Color& color   = bStatic ? Color::V_Gray : moving;

	// Note: Where the model is drawn, as the bodies can be a step ahead
	const PhysicsActor& actor = *entity.GetActor();
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		DrawCollider( App::GetEditor()->GetDebugDraw(), actor.GetCollider( i ), actor.GetBody( i ).GetInterpolatedPose(), bTouched ? Color::V_Orange : color );
	}
}
