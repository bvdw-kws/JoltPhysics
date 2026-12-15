// Copyright (C) 2024 Van de Walle Bastien
// SPDX-License-Identifier: MIT

#pragma once

#include "CoreMinimal.h"
#include "Physics/JPRPhysicsTypes.h"

#if WITH_JOLT_PHYSICS
namespace JPH
{
	class PhysicsSystem;
	class StateRecorderFilter;
}

class FJPRPhysicsBody;

/**
 * Operations on a Jolt physics system that only need the JPH::PhysicsSystem, not the world subsystem that owns it.
 * UJPRPhysicsSubsystem forwards to these, and tests run them on a standalone JPH::PhysicsSystem, so both use the same code.
 * None of them lock anything beyond what Jolt locks: the caller owns the physics access.
 */
namespace JPR::PhysicsWorld
{
	/**
	 * Saves the Jolt world state, then the state of each body (FJPRPhysicsBody::SaveBodyState), in the given order.
	 * Restore with the same bodies in the same order.
	 */
	JOLTPHYSICSRUNTIME_API TArray<uint8> SaveState(const JPH::PhysicsSystem& PhysicsSystem, TConstArrayView<TSharedPtr<FJPRPhysicsBody>> Bodies,
		const JPH::StateRecorderFilter* Filter = nullptr);

	/** Restores a state written by SaveState. Returns false if Jolt rejected it (the bodies are then left untouched). */
	JOLTPHYSICSRUNTIME_API bool RestoreState(JPH::PhysicsSystem& PhysicsSystem, TConstArrayView<uint8> StateData, TConstArrayView<TSharedPtr<FJPRPhysicsBody>> Bodies,
		const JPH::StateRecorderFilter* Filter = nullptr);

	/** Adds a fixed constraint between two existing bodies (the constraint point is auto-detected). */
	JOLTPHYSICSRUNTIME_API bool CreateFixedConstraint(JPH::PhysicsSystem& PhysicsSystem, uint32 BodyID1, uint32 BodyID2, bool bActivate);

	/** Removes every two-body constraint between the two bodies. */
	JOLTPHYSICSRUNTIME_API void RemoveFixedConstraints(JPH::PhysicsSystem& PhysicsSystem, uint32 BodyID1, uint32 BodyID2);

	JOLTPHYSICSRUNTIME_API void SetBodyObjectLayer(JPH::PhysicsSystem& PhysicsSystem, uint32 BodyID, uint16 Layer);
	JOLTPHYSICSRUNTIME_API EJPRPhysicsMotionType GetBodyMotionType(const JPH::PhysicsSystem& PhysicsSystem, uint32 BodyID);
	JOLTPHYSICSRUNTIME_API void SetBodyMotionType(JPH::PhysicsSystem& PhysicsSystem, uint32 BodyID, EJPRPhysicsMotionType MotionType, EJPRPhysicsActivation ActivationMode);

	/**
	 * Removes AddedBodyIDs from the simulation, then destroys BodyIDs, each in one batched Jolt call.
	 * AddedBodyIDs must be a subset of BodyIDs. Used to release many bodies at once (see FJPRPhysicsBody::DetachForBatchRelease).
	 */
	JOLTPHYSICSRUNTIME_API void RemoveAndDestroyBodies(JPH::PhysicsSystem& PhysicsSystem, TConstArrayView<uint32> AddedBodyIDs, TConstArrayView<uint32> BodyIDs);
}
#endif // WITH_JOLT_PHYSICS
