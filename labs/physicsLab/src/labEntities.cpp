#include "labEntities.h"

#include <components/colliderComponent.h>
#include <components/modelComponent.h>
#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <gfx/color.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <scene/level.h>

namespace
{
// Note: What the model assets measure, as a ColliderComponent's shapes do by default
constexpr float kModelRadius = 0.5f;
constexpr float kModelHeight = 2.0f;

bool IsAsleep( const Entity& entity )
{
	const RigidBodyComponent* body = entity.GetComponent<RigidBodyComponent>();
	return body != nullptr && body->GetBody().IsAsleep();
}

const char* GetMaterial( const Entity& entity, bool bTouched )
{
	if( bTouched )
		return "lab_touching";
	if( entity.GetComponent<RigidBodyComponent>() == nullptr )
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

	entity.AddComponent<ColliderComponent>();
	if( type != BodyType::Static )
	{
		entity.AddComponent<RigidBodyComponent>()->SetType( type );
	}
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
	entity.GetComponent<ColliderComponent>()->SetBox( Vec3::V_One );
	entity.SetScale( size );
	return entity;
}

Entity& AddLabSphere( float radius, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "sphere", pose, BodyType::Dynamic );
	entity.GetComponent<ColliderComponent>()->SetSphere( kModelRadius );
	entity.SetScale( Vec3::V_One * Scalar( radius / kModelRadius ) );
	return entity;
}

Entity& AddLabCylinder( float radius, float height, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "cylinder", pose, BodyType::Dynamic );
	entity.GetComponent<ColliderComponent>()->SetCylinder( kModelRadius, kModelHeight );
	entity.SetScale( Vec3( radius / kModelRadius, height / kModelHeight, radius / kModelRadius ) );
	return entity;
}

Entity& AddLabCapsule( float radius, const RigidTransform& pose )
{
	Entity& entity = AddEntity( "capsule", pose, BodyType::Dynamic );
	entity.GetComponent<ColliderComponent>()->SetCapsule( kModelRadius, kModelHeight );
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
	entity.GetComponent<ColliderComponent>()->SetCompound( colliderName );
	return entity;
}

Entity& AddLabMesh( const char* modelName, float size, const RigidTransform& pose )
{
	Entity& entity = AddEntity( modelName, pose, BodyType::Static );
	SetModelSize( entity, size );
	entity.GetComponent<ColliderComponent>()->SetMesh( modelName );
	return entity;
}

Entity& AddLabCompound( const char* name, const RigidTransform& pose )
{
	Entity& entity = AddEntity( name, pose, BodyType::Dynamic );
	entity.GetComponent<ColliderComponent>()->SetCompound( name );
	return entity;
}

Entity& AddLabRagdoll( const RigidTransform& pose )
{
	constexpr float kMass = 74.0f;

	Entity& entity = AddLabCompound( "humanoid", pose );
	entity.GetComponent<RigidBodyComponent>()->SetMass( kMass );
	return entity;
}

void DrawLabEntity( Entity& entity, LabView view, bool bTouched )
{
	const ColliderComponent& component = *entity.GetComponent<ColliderComponent>();
	const bool               bMesh     = component.GetType() == ColliderType::Mesh;
	const bool               bModel    = entity.GetComponent<ModelComponent>() != nullptr;
	ShowModel( entity, bMesh || view != LabView::Wireframe, bTouched );
	if( bMesh || ( bModel && view == LabView::Solid ) )
		return;

	const Color& moving = IsAsleep( entity ) ? Color::V_SteelBlue : Color::V_LightBlue;

	// Note: Where the model is drawn, as the bodies can be a step ahead
	for( u32 i = 0; i < component.GetColliderCount(); ++i )
	{
		const Collider&      collider = component.GetCollider( i );
		const RigidBody*     body     = collider.GetBody();
		const RigidTransform pose     = body != nullptr ? body->GetInterpolatedPose() : collider.GetPose();
		const Color&         color    = body != nullptr ? moving : Color::V_Gray;
		DrawCollider( App::GetEditor()->GetDebugDraw(), collider, pose, bTouched ? Color::V_Orange : color );
	}
}
