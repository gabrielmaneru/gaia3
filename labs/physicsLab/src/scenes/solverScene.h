#pragma once

#include "entityScene.h"
#include "labEntities.h"

#include <core/math/rigidTransform.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/solver/solver.h>
#include <core/system/types.h>

// Entities that fall, stack, slide, roll and bounce
class SolverScene : public EntityScene
{
public:
	SolverScene();

	const char* GetName() const override { return "Solver"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

	// Note: Pushes the body that was clicked
	void OnClicked( const Ray& ray ) override { PushAt( ray, m_Push ); }

private:
	// Note: In the order that the constructor adds them
	enum class Setup : u8
	{
		Stack,
		Towers,
		Pile,
		Hulls,
		Bounce,
		Slope,
		Rolling,
		Compounds,
		Locked,
		Count
	};

	enum class Shapes : u8
	{
		Simple, // Spheres, boxes, capsules and cylinders
		Models,
		Compounds
	};

	Setup GetOpenSetup() const { return static_cast<Setup>( GetSetup() ); }

	void Build() override;

	// Note: The space is between each box and the one under it
	void AddTower( float x, int count, float speed, float space = 0.0f );
	void AddWalls();
	void BuildSlope();
	void BuildLocked();
	void BuildRolling();

	// Note: Three cylinders that roll down a slope beside the balls
	void AddRollingCylinders();

	// Note: The color of the locks of a capsule
	LabTint GetTint( u64 entity ) const;
	void    DrawLockedArrows() const;
	void    DrawRollingEnds() const;

	void    AddShapes( int count, float height, Shapes shapes );
	Entity& AddShape( int index, Shapes shapes, const RigidTransform& pose );
	void    ThrowBall();

	// Note: Sets the scene's friction and restitution on the entity
	Entity& Add( Entity& entity );

	int            m_StackHeight     = 10;
	float          m_TowerSpeed      = 10.0f;
	int            m_PileCount       = 100;
	int            m_HullCount       = 40;
	int            m_CompoundCount   = 40;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
	bool           m_bShowCentroids  = false;
	bool           m_bInShapes       = false;
	float          m_Push            = 5.0f;
	SolverSettings m_SolverSettings  = {};

	// Note: The scene draws the colliders itself, so those are off here
	PhysicsDrawSettings m_DrawSettings;
};
