// Copyright (C) 2024 Van de Walle Bastien
// SPDX-License-Identifier: MIT

#include "System/JPRPhysicsWorldUtils.h"

#if WITH_JOLT_PHYSICS
#include "Physics/JPRPhysicsBody.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>

namespace JPR::PhysicsWorld
{
	namespace Private
	{
		/** JPH::BodyInterface batch calls take a mutable JPH::BodyID array (RemoveBodies reorders it). */
		void ToJoltBodyIDs(const TConstArrayView<uint32> BodyIDs, TArray<JPH::BodyID>& OutJoltBodyIDs)
		{
			OutJoltBodyIDs.Reset(BodyIDs.Num());
			for (const uint32 BodyID : BodyIDs)
			{
				OutJoltBodyIDs.Emplace(BodyID);
			}
		}
	}

	TArray<uint8> SaveState(const JPH::PhysicsSystem& PhysicsSystem, const TConstArrayView<TSharedPtr<FJPRPhysicsBody>> Bodies,
		const JPH::StateRecorderFilter* Filter)
	{
		JPH::StateRecorderImpl State;
		PhysicsSystem.SaveState(State, JPH::EStateRecorderState::All, Filter);
		for (const TSharedPtr<FJPRPhysicsBody>& Body : Bodies)
		{
			if (ensure(Body.IsValid()))
			{
				Body->SaveBodyState(State);
			}
		}

		const std::string& Data = State.GetData();
		return TArray<uint8>(reinterpret_cast<const uint8*>(Data.data()), static_cast<int32>(Data.size()));
	}

	bool RestoreState(JPH::PhysicsSystem& PhysicsSystem, const TConstArrayView<uint8> StateData, const TConstArrayView<TSharedPtr<FJPRPhysicsBody>> Bodies,
		const JPH::StateRecorderFilter* Filter)
	{
		JPH::StateRecorderImpl State;
		State.WriteBytes(StateData.GetData(), StateData.Num());
		State.Rewind();
		if (!ensure(PhysicsSystem.RestoreState(State, Filter)))
		{
			return false;
		}

		for (const TSharedPtr<FJPRPhysicsBody>& Body : Bodies)
		{
			if (ensure(Body.IsValid()))
			{
				Body->RestoreBodyState(State);
			}
		}
		return true;
	}

	bool CreateFixedConstraint(JPH::PhysicsSystem& PhysicsSystem, const uint32 BodyID1, const uint32 BodyID2, const bool bActivate)
	{
		JPH::FixedConstraintSettings ConstraintSettings;
		ConstraintSettings.mAutoDetectPoint = true;

		const JPH::BodyID ConstraintBodies[] = { JPH::BodyID(BodyID1), JPH::BodyID(BodyID2) };
		JPH::TwoBodyConstraint* Constraint = nullptr;
		{
			JPH::BodyLockMultiWrite Lock(PhysicsSystem.GetBodyLockInterface(), ConstraintBodies, UE_ARRAY_COUNT(ConstraintBodies));
			JPH::Body* Body1 = Lock.GetBody(0);
			JPH::Body* Body2 = Lock.GetBody(1);
			if (!ensure(Body1 != nullptr) || !ensure(Body2 != nullptr))
			{
				return false;
			}
			Constraint = ConstraintSettings.Create(*Body1, *Body2);
		}

		if (Constraint == nullptr)
		{
			return false;
		}

		PhysicsSystem.AddConstraint(Constraint);
		if (bActivate)
		{
			PhysicsSystem.GetBodyInterface().ActivateConstraint(Constraint);
		}
		return true;
	}

	void RemoveFixedConstraints(JPH::PhysicsSystem& PhysicsSystem, const uint32 BodyID1, const uint32 BodyID2)
	{
		const JPH::BodyID ConstraintBodies[] = { JPH::BodyID(BodyID1), JPH::BodyID(BodyID2) };
		const JPH::Constraints Constraints = PhysicsSystem.GetConstraints();
		for (JPH::Constraint* Constraint : Constraints)
		{
			const JPH::TwoBodyConstraint* TwoBodyConstraint = static_cast<JPH::TwoBodyConstraint*>(Constraint);
			const JPH::Body* Body1 = TwoBodyConstraint->GetBody1();
			const JPH::Body* Body2 = TwoBodyConstraint->GetBody2();
			if (ensure(Body1 != nullptr && Body2 != nullptr)
				&& (Body1->GetID() == ConstraintBodies[0] || Body1->GetID() == ConstraintBodies[1])
				&& (Body2->GetID() == ConstraintBodies[0] || Body2->GetID() == ConstraintBodies[1]))
			{
				PhysicsSystem.RemoveConstraint(Constraint);
			}
		}
	}

	void SetBodyObjectLayer(JPH::PhysicsSystem& PhysicsSystem, const uint32 BodyID, const uint16 Layer)
	{
		PhysicsSystem.GetBodyInterface().SetObjectLayer(JPH::BodyID(BodyID), static_cast<JPH::ObjectLayer>(Layer));
	}

	EJPRPhysicsMotionType GetBodyMotionType(const JPH::PhysicsSystem& PhysicsSystem, const uint32 BodyID)
	{
		return static_cast<EJPRPhysicsMotionType>(PhysicsSystem.GetBodyInterface().GetMotionType(JPH::BodyID(BodyID)));
	}

	void SetBodyMotionType(JPH::PhysicsSystem& PhysicsSystem, const uint32 BodyID, const EJPRPhysicsMotionType MotionType, const EJPRPhysicsActivation ActivationMode)
	{
		PhysicsSystem.GetBodyInterface().SetMotionType(JPH::BodyID(BodyID), static_cast<JPH::EMotionType>(MotionType), static_cast<JPH::EActivation>(ActivationMode));
	}

	void RemoveAndDestroyBodies(JPH::PhysicsSystem& PhysicsSystem, const TConstArrayView<uint32> AddedBodyIDs, const TConstArrayView<uint32> BodyIDs)
	{
		JPH::BodyInterface& BodyInterface = PhysicsSystem.GetBodyInterface();
		TArray<JPH::BodyID> JoltBodyIDs;
		if (AddedBodyIDs.Num() > 0)
		{
			Private::ToJoltBodyIDs(AddedBodyIDs, JoltBodyIDs);
			BodyInterface.RemoveBodies(JoltBodyIDs.GetData(), JoltBodyIDs.Num());
		}
		if (BodyIDs.Num() > 0)
		{
			Private::ToJoltBodyIDs(BodyIDs, JoltBodyIDs);
			BodyInterface.DestroyBodies(JoltBodyIDs.GetData(), JoltBodyIDs.Num());
		}
	}
}
#endif // WITH_JOLT_PHYSICS
