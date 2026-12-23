#pragma once

#include "entityScene.h"

#include <core/math/rigidTransform.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/solver/solver.h>
#include <core/system/types.h>

// Entities that fall, stack, slide and bounce
class SolverScene : public EntityScene
{
public:
	const char* GetName() const override { return "Solver"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

	// Note: Pushes the body under it
	void OnClicked( const Ray& ray ) override { PushAt( ray, m_Push ); }

private:
	enum class Setup : u8
	{
		Stack,
		Towers,
		Pile,
		Hulls,
		Bounce,
		Slope,
		Cylinders,
		Mesh,
		Compounds,
		Locked,
		Rolling,
		Crowd,
		Count
	};

	enum class Shapes : u8
	{
		Simple, // Spheres, boxes, capsules and cylinders
		Models,
		Compounds
	};

	void Build() override;
	void AddTower( float x, int count, float speed );
	void AddWalls();
	void BuildCylinders();
	void BuildLocked();
	void BuildRolling();
	void BuildCrowd();
	void AddPyramid( const Vec3& place );
	void DrawRollingEnds() const;

	void    AddShapes( int count, float height, Shapes shapes );
	Entity& AddShape( int index, Shapes shapes, const RigidTransform& pose );
	void    ThrowBall();

	// Note: With the scene's friction and restitution
	Entity& Add( Entity& entity );

	Setup          m_Setup           = Setup::Stack;
	int            m_StackHeight     = 10;
	float          m_TowerSpeed      = 10.0f;
	int            m_PileCount       = 100;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
	bool           m_bShowCentroids  = false;
	bool           m_bInShapes       = false;
	float          m_Push            = 5.0f;
	SolverSettings m_SolverSettings  = {};

	// Note: The scene draws the colliders itself
	PhysicsDrawSettings m_DrawSettings;
};
