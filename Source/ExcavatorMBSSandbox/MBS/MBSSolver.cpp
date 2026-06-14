#include "MBSSolver.h"
#include "MBSJoint.h"

UMBSSolver::UMBSSolver()
{
	IntegratorType = EMBSIntegratorType::EulerSemiImplicit;
	FixedTimestep = 1.0f / 480.0f;
	MaxSubsteps = 32;
	Gravity = FVector(0, 0, -981.0f);
	GlobalLinearDamping = 0.05f;
	GlobalAngularDamping = 0.05f;
	bIsInitialized = false;
	AccumulatedTime = 0.0f;
	RootBody = nullptr;
	PreviousTotalEnergy = 0.0f;
	RecoveryCounter = 0;
	InternalState = EMBSSolverState::Stable;

	MaxLinearVelocityPerStep = 500.0f;
	MaxAngularVelocityPerStep = 5.0f;
	MaxLinearAcceleration = 50000.0f;
	MaxAngularAcceleration = 50.0f;
	MaxPositionDeltaPerSubstep = 100.0f;
	MaxRotationDeltaPerSubstep = 0.1f;
	MaxJointTorque = 1.0e8f;
	MaxConstraintForce = 5.0e6f;
	WorldBoundsMinZ = -5000.0f;
	WorldBoundsMaxZ = 20000.0f;
	WorldBoundsHorizontal = 100000.0f;
	EnergyExplosionThreshold = 2.5f;
	EnergyWarningThreshold = 1.5f;
	EmergencyDampingFactor = 0.1f;
	RecoverySteps = 60;
	bEnableEmergencyFuse = true;
	bAutoRollbackOnExplosion = true;
	TorqueRampingTime = 0.05f;
	bEnableTorqueRamping = true;
}

void UMBSSolver::Initialize()
{
	UpdateBodyIndices();

	for (UMBSRigidBody* Body : Bodies)
	{
		Body->I_i = Body->GetSpatialInertia();
		Body->PrevState = Body->State;
	}

	if (RootBody)
	{
		RollbackRootState = RootBody->State;
	}

	PrevJointTorques.Init(0.0f, Joints.Num());
	TargetJointTorques.Init(0.0f, Joints.Num());

	UpdateBodyTransformsFromState();
	PreviousTotalEnergy = ComputeTotalEnergy();
	bIsInitialized = true;
	SolverStats.SolverState = EMBSSolverState::Stable;
	SolverStats.EmergencyTriggerCount = 0;
	InternalState = EMBSSolverState::Stable;
}

void UMBSSolver::UpdateBodyIndices()
{
	Bodies.Empty();
	Joints.Empty();

	if (!RootBody) return;

	TArray<UMBSRigidBody*> Queue;
	Queue.Add(RootBody);
	int32 BodyIdx = 0;
	int32 JointIdx = 0;

	while (Queue.Num() > 0)
	{
		UMBSRigidBody* Current = Queue[0];
		Queue.RemoveAt(0);

		Current->BodyIndex = BodyIdx++;
		Bodies.Add(Current);

		for (UMBSJoint* ChildJoint : Current->ChildJoints)
		{
			if (ChildJoint && ChildJoint->ChildBody)
			{
				ChildJoint->JointIndex = JointIdx++;
				Joints.Add(ChildJoint);
				Queue.Add(ChildJoint->ChildBody);
			}
		}
	}
}

UMBSRigidBody* UMBSSolver::AddRigidBody(FName InName, UMBSRigidBody* Parent, const FTransform& RelativeTransform)
{
	UMBSRigidBody* NewBody = NewObject<UMBSRigidBody>(this);
	NewBody->BodyName = InName;
	NewBody->State.Position = RelativeTransform.GetLocation();
	NewBody->State.Rotation = RelativeTransform.GetRotation();

	if (!RootBody)
	{
		RootBody = NewBody;
	}
	else if (Parent)
	{
		FTransform WorldTransform = FTransform(Parent->State.Rotation, Parent->State.Position) * RelativeTransform;
		NewBody->State.Position = WorldTransform.GetLocation();
		NewBody->State.Rotation = WorldTransform.GetRotation();
	}

	return NewBody;
}

UMBSJoint* UMBSSolver::AddJoint(FName InName, EMBSJointType InType, UMBSRigidBody* Parent, UMBSRigidBody* Child,
	const FVector& AnchorOnParent /*= FVector::ZeroVector*/,
	const FVector& AnchorOnChild /*= FVector::ZeroVector*/,
	EMBSJointAxis Axis /*= EMBSJointAxis::Z*/)
{
	if (!Parent || !Child) return nullptr;

	UMBSJoint* NewJoint = nullptr;

	switch (InType)
	{
	case EMBSJointType::Revolute:
		NewJoint = NewObject<UMBSRevoluteJoint>(this);
		break;
	case EMBSJointType::Prismatic:
		NewJoint = NewObject<UMBSPrismaticJoint>(this);
		break;
	case EMBSJointType::Fixed:
		NewJoint = NewObject<UMBSFixedJoint>(this);
		break;
	case EMBSJointType::Spherical:
		NewJoint = NewObject<UMBSSphericalJoint>(this);
		break;
	default:
		NewJoint = NewObject<UMBSFixedJoint>(this);
		break;
	}

	NewJoint->JointName = InName;
	NewJoint->JointAxis = Axis;
	NewJoint->AnchorOnParent = AnchorOnParent;
	NewJoint->AnchorOnChild = AnchorOnChild;
	NewJoint->ParentBody = Parent;
	NewJoint->ChildBody = Child;

	Parent->ChildJoints.Add(NewJoint);
	Child->ParentJoint = NewJoint;

	return NewJoint;
}

void UMBSSolver::Step(float DeltaTime)
{
	if (!bIsInitialized)
	{
		Initialize();
	}

	if (DeltaTime <= 0.0f) return;

	const float MaxFrameDelta = 0.05f;
	DeltaTime = FMath::Min(DeltaTime, MaxFrameDelta);

	AccumulatedTime += DeltaTime;
	int32 NumSteps = 0;

	while (AccumulatedTime >= FixedTimestep && NumSteps < MaxSubsteps)
	{
		float SubDt = FixedTimestep;
		if (InternalState == EMBSSolverState::Emergency || InternalState == EMBSSolverState::Recovery)
		{
			SubDt = FixedTimestep * 0.5f;
		}

		StepFixed(SubDt);
		AccumulatedTime -= SubDt;
		NumSteps++;
	}

	if (NumSteps >= MaxSubsteps && AccumulatedTime > FixedTimestep)
	{
		AccumulatedTime = 0.0f;
	}
}

void UMBSSolver::StepFixed(float InTimestep)
{
	float PrevEnergy = ComputeTotalEnergy();

	for (UMBSRigidBody* Body : Bodies)
	{
		Body->PrevState = Body->State;
	}

	if (bEnableTorqueRamping)
	{
		RampTorques(InTimestep);
	}

	ClampJointTorques();

	ComputeKinematics();
	ComputeForwardDynamics();

	ClampBodyAccelerations();

	Integrate(InTimestep);

	ClampBodyVelocities();
	CheckForNaN();

	if (bEnableEmergencyFuse)
	{
		float NewEnergy = ComputeTotalEnergy();
		UpdateStabilityMonitor(PrevEnergy, NewEnergy);
	}

	EnforceWorldBounds();

	for (UMBSJoint* Joint : Joints)
	{
		Joint->ApplyJointLimits();
	}

	UpdateBodyTransformsFromState();

	for (UMBSRigidBody* Body : Bodies)
	{
		Body->ExternalForce = FVector::ZeroVector;
		Body->ExternalTorque = FVector::ZeroVector;
	}

	SolverStats.TotalKineticEnergy = 0.0f;
	SolverStats.TotalPotentialEnergy = 0.0f;
	SolverStats.PeakJointTorque = 0.0f;
	SolverStats.PeakLinearVelocity = 0.0f;
	SolverStats.PeakAngularVelocity = 0.0f;

	for (UMBSRigidBody* Body : Bodies)
	{
		float LinVel = Body->State.LinearVelocity.Size();
		float AngVel = Body->State.AngularVelocity.Size();
		SolverStats.PeakLinearVelocity = FMath::Max(SolverStats.PeakLinearVelocity, LinVel);
		SolverStats.PeakAngularVelocity = FMath::Max(SolverStats.PeakAngularVelocity, AngVel);
	}

	for (UMBSJoint* Joint : Joints)
	{
		SolverStats.PeakJointTorque = FMath::Max(SolverStats.PeakJointTorque, FMath::Abs(Joint->JointState.Torque));
	}

	SolverStats.SolverState = InternalState;
}

void UMBSSolver::RampTorques(float dt)
{
	if (PrevJointTorques.Num() != Joints.Num())
	{
		PrevJointTorques.Init(0.0f, Joints.Num());
	}

	float RampFactor = (TorqueRampingTime > KINDA_SMALL_NUMBER)
		? FMath::Min(1.0f, dt / TorqueRampingTime)
		: 1.0f;

	for (int32 i = 0; i < Joints.Num(); i++)
	{
		UMBSJoint* Joint = Joints[i];
		float CurrentTorque = Joint->JointState.Torque;
		float PrevTorque = PrevJointTorques[i];

		float MaxDelta = MaxJointTorque * RampFactor * 0.5f;
		float TorqueDelta = CurrentTorque - PrevTorque;
		TorqueDelta = FMath::Clamp(TorqueDelta, -MaxDelta, MaxDelta);

		float NewTorque = PrevTorque + TorqueDelta;
		NewTorque = FMath::Clamp(NewTorque, -MaxJointTorque, MaxJointTorque);

		Joint->JointState.Torque = NewTorque;
		Joint->tau = NewTorque;
		PrevJointTorques[i] = NewTorque;
	}
}

void UMBSSolver::ClampJointTorques()
{
	for (UMBSJoint* Joint : Joints)
	{
		float TorqueLimit = FMath::Min(Joint->MaxTorque, MaxJointTorque);
		if (InternalState == EMBSSolverState::Emergency)
		{
			TorqueLimit *= 0.3f;
		}
		Joint->JointState.Torque = FMath::Clamp(Joint->JointState.Torque, -TorqueLimit, TorqueLimit);
		Joint->tau = Joint->JointState.Torque;
	}
}

void UMBSSolver::ClampBodyAccelerations()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body->State.LinearAcceleration.Size() > MaxLinearAcceleration)
		{
			Body->State.LinearAcceleration = Body->State.LinearAcceleration.GetSafeNormal() * MaxLinearAcceleration;
		}
		if (Body->State.AngularAcceleration.Size() > MaxAngularAcceleration)
		{
			Body->State.AngularAcceleration = Body->State.AngularAcceleration.GetSafeNormal() * MaxAngularAcceleration;
		}

		Body->a_i.Top = Body->State.AngularAcceleration;
		Body->a_i.Bottom = Body->State.LinearAcceleration;
	}

	for (UMBSJoint* Joint : Joints)
	{
		if (FMath::IsNaN(Joint->qdd) || FMath::IsInf(Joint->qdd))
		{
			Joint->qdd = 0.0f;
		}
		float MaxAccel = (Joint->JointType == EMBSJointType::Revolute)
			? MaxAngularAcceleration : MaxLinearAcceleration;
		Joint->qdd = FMath::Clamp(Joint->qdd, -MaxAccel, MaxAccel);
		Joint->JointState.Acceleration = Joint->qdd;
	}
}

void UMBSSolver::ClampBodyVelocities()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		float LinSpeed = Body->State.LinearVelocity.Size();
		float MaxLin = (InternalState == EMBSSolverState::Emergency)
			? MaxLinearVelocityPerStep * 0.3f
			: MaxLinearVelocityPerStep;

		if (LinSpeed > MaxLin)
		{
			Body->State.LinearVelocity *= MaxLin / LinSpeed;
		}

		float AngSpeed = Body->State.AngularVelocity.Size();
		float MaxAng = (InternalState == EMBSSolverState::Emergency)
			? MaxAngularVelocityPerStep * 0.3f
			: MaxAngularVelocityPerStep;

		if (AngSpeed > MaxAng)
		{
			Body->State.AngularVelocity *= MaxAng / AngSpeed;
		}

		Body->v_i.Top = Body->State.AngularVelocity;
		Body->v_i.Bottom = Body->State.LinearVelocity;
	}

	for (UMBSJoint* Joint : Joints)
	{
		if (FMath::IsNaN(Joint->qd) || FMath::IsInf(Joint->qd))
		{
			Joint->qd = 0.0f;
		}
		float MaxVel = Joint->MaxVelocity;
		if (InternalState == EMBSSolverState::Emergency)
		{
			MaxVel *= 0.3f;
		}
		Joint->qd = FMath::Clamp(Joint->qd, -MaxVel, MaxVel);
		Joint->JointState.Velocity = Joint->qd;
	}
}

void UMBSSolver::CheckForNaN()
{
	bool bFoundNaN = false;

	for (UMBSRigidBody* Body : Bodies)
	{
		auto CheckVec = [&](FVector& V)
		{
			if (FMath::IsNaN(V.X) || FMath::IsNaN(V.Y) || FMath::IsNaN(V.Z) ||
				FMath::IsInf(V.X) || FMath::IsInf(V.Y) || FMath::IsInf(V.Z))
			{
				V = FVector::ZeroVector;
				bFoundNaN = true;
			}
		};

		auto CheckQuat = [&](FQuat& Q)
		{
			if (FMath::IsNaN(Q.X) || FMath::IsNaN(Q.Y) || FMath::IsNaN(Q.Z) || FMath::IsNaN(Q.W) ||
				FMath::IsInf(Q.X) || FMath::IsInf(Q.Y) || FMath::IsInf(Q.Z) || FMath::IsInf(Q.W))
			{
				Q = FQuat::Identity;
				bFoundNaN = true;
			}
			else
			{
				Q.Normalize();
			}
		};

		CheckVec(Body->State.Position);
		CheckVec(Body->State.LinearVelocity);
		CheckVec(Body->State.LinearAcceleration);
		CheckVec(Body->State.AngularVelocity);
		CheckVec(Body->State.AngularAcceleration);
		CheckQuat(Body->State.Rotation);
	}

	for (UMBSJoint* Joint : Joints)
	{
		if (FMath::IsNaN(Joint->q) || FMath::IsInf(Joint->q)) { Joint->q = 0.0f; bFoundNaN = true; }
		if (FMath::IsNaN(Joint->qd) || FMath::IsInf(Joint->qd)) { Joint->qd = 0.0f; bFoundNaN = true; }
		if (FMath::IsNaN(Joint->qdd) || FMath::IsInf(Joint->qdd)) { Joint->qdd = 0.0f; bFoundNaN = true; }
		if (FMath::IsNaN(Joint->tau) || FMath::IsInf(Joint->tau)) { Joint->tau = 0.0f; bFoundNaN = true; }
	}

	if (bFoundNaN && bEnableEmergencyFuse)
	{
		TriggerEmergencyFuse();
	}
}

void UMBSSolver::EnforceWorldBounds()
{
	float HBound = WorldBoundsHorizontal;

	for (UMBSRigidBody* Body : Bodies)
	{
		FVector& Pos = Body->State.Position;

		Pos.X = FMath::Clamp(Pos.X, -HBound, HBound);
		Pos.Y = FMath::Clamp(Pos.Y, -HBound, HBound);

		if (Pos.Z < WorldBoundsMinZ)
		{
			Pos.Z = WorldBoundsMinZ;
			if (Body->State.LinearVelocity.Z < 0)
			{
				Body->State.LinearVelocity.Z = 0.0f;
			}
		}
		if (Pos.Z > WorldBoundsMaxZ)
		{
			Pos.Z = WorldBoundsMaxZ;
			if (Body->State.LinearVelocity.Z > 0)
			{
				Body->State.LinearVelocity.Z = 0.0f;
			}
		}

		FVector Delta = Pos - Body->PrevState.Position;
		float DeltaSize = Delta.Size();
		if (DeltaSize > MaxPositionDeltaPerSubstep)
		{
			Pos = Body->PrevState.Position + Delta.GetSafeNormal() * MaxPositionDeltaPerSubstep;
			Body->State.LinearVelocity = (Pos - Body->PrevState.Position) / FixedTimestep;
		}
	}
}

float UMBSSolver::MeasureEnergy() const
{
	return ComputeTotalEnergy();
}

void UMBSSolver::UpdateStabilityMonitor(float PrevEnergy, float NewEnergy)
{
	SolverStats.TotalKineticEnergy = 0.0f;
	SolverStats.TotalPotentialEnergy = 0.0f;

	for (UMBSRigidBody* Body : Bodies)
	{
		float LinKE = 0.5f * Body->Mass * Body->State.LinearVelocity.SizeSquared();
		FVector Inertia = Body->InertiaDiagonal;
		float AngKE = 0.5f * (Inertia.X * Body->State.AngularVelocity.X * Body->State.AngularVelocity.X +
							  Inertia.Y * Body->State.AngularVelocity.Y * Body->State.AngularVelocity.Y +
							  Inertia.Z * Body->State.AngularVelocity.Z * Body->State.AngularVelocity.Z);
		SolverStats.TotalKineticEnergy += LinKE + AngKE;

		float Height = FMath::Max(0.0f, Body->State.Position.Z);
		SolverStats.TotalPotentialEnergy += Body->Mass * 981.0f * Height;
	}

	if (PrevEnergy > KINDA_SMALL_NUMBER)
	{
		SolverStats.EnergyGrowthRatio = NewEnergy / PrevEnergy;
	}
	else
	{
		SolverStats.EnergyGrowthRatio = 1.0f;
	}

	if (InternalState == EMBSSolverState::Recovery)
	{
		RecoveryCounter--;
		if (RecoveryCounter <= 0)
		{
			InternalState = EMBSSolverState::Stable;
			SolverStats.SolverState = InternalState;
		}
		return;
	}

	if (InternalState == EMBSSolverState::Emergency)
	{
		InternalState = EMBSSolverState::Recovery;
		RecoveryCounter = RecoverySteps;
		SolverStats.SolverState = InternalState;
		return;
	}

	if (SolverStats.EnergyGrowthRatio > EnergyExplosionThreshold ||
		SolverStats.PeakLinearVelocity > MaxLinearVelocityPerStep * 3.0f)
	{
		TriggerEmergencyFuse();
	}
	else if (SolverStats.EnergyGrowthRatio > EnergyWarningThreshold)
	{
		InternalState = EMBSSolverState::Warning;
		SolverStats.SolverState = InternalState;
		ApplyEmergencyDamping(0.5f);
	}
	else if (InternalState == EMBSSolverState::Warning && SolverStats.EnergyGrowthRatio < 1.1f)
	{
		InternalState = EMBSSolverState::Stable;
		SolverStats.SolverState = InternalState;
	}

	PreviousTotalEnergy = NewEnergy;
}

void UMBSSolver::TriggerEmergencyFuse()
{
	SolverStats.EmergencyTriggerCount++;
	InternalState = EMBSSolverState::Emergency;
	SolverStats.SolverState = InternalState;

	if (bAutoRollbackOnExplosion)
	{
		RollbackToPrevState();
	}

	ApplyEmergencyDamping(EmergencyDampingFactor);

	for (UMBSJoint* Joint : Joints)
	{
		Joint->JointState.Torque = 0.0f;
		Joint->tau = 0.0f;
	}

	UE_LOG(LogTemp, Warning, TEXT("MBS Solver EMERGENCY FUSE triggered! Count=%d, EnergyRatio=%.2f"),
		SolverStats.EmergencyTriggerCount, SolverStats.EnergyGrowthRatio);
}

void UMBSSolver::RollbackToPrevState()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		Body->State = Body->PrevState;
	}

	for (UMBSJoint* Joint : Joints)
	{
		Joint->qd *= 0.1f;
		Joint->qdd = 0.0f;
		Joint->JointState.Velocity = Joint->qd;
		Joint->JointState.Acceleration = 0.0f;
	}

	UpdateBodyTransformsFromState();
}

float UMBSSolver::ComputeTotalEnergy() const
{
	float TotalE = 0.0f;

	for (UMBSRigidBody* Body : Bodies)
	{
		float LinKE = 0.5f * Body->Mass * Body->State.LinearVelocity.SizeSquared();
		FVector Inertia = Body->InertiaDiagonal;
		float AngKE = 0.5f * (Inertia.X * Body->State.AngularVelocity.X * Body->State.AngularVelocity.X +
							  Inertia.Y * Body->State.AngularVelocity.Y * Body->State.AngularVelocity.Y +
							  Inertia.Z * Body->State.AngularVelocity.Z * Body->State.AngularVelocity.Z);
		float Height = FMath::Max(0.0f, Body->State.Position.Z);
		float PE = Body->Mass * 981.0f * Height;
		TotalE += LinKE + AngKE + PE;
	}

	return FMath::Max(0.0f, TotalE);
}

void UMBSSolver::ApplyEmergencyDamping(float DampingFactor)
{
	for (UMBSRigidBody* Body : Bodies)
	{
		Body->State.LinearVelocity *= DampingFactor;
		Body->State.AngularVelocity *= DampingFactor;
		Body->State.LinearAcceleration = FVector::ZeroVector;
		Body->State.AngularAcceleration = FVector::ZeroVector;
	}

	for (UMBSJoint* Joint : Joints)
	{
		Joint->qd *= DampingFactor;
		Joint->qdd = 0.0f;
		Joint->JointState.Velocity = Joint->qd;
		Joint->JointState.Acceleration = 0.0f;
	}
}

void UMBSSolver::ComputeKinematics()
{
	for (UMBSJoint* Joint : Joints)
	{
		Joint->q = Joint->JointState.Position;
		Joint->qd = Joint->JointState.Velocity;
		Joint->tau = Joint->JointState.Torque;
		Joint->S = Joint->GetMotionSubspace();
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			Body->X_0_i = FSpatialTransform(Body->State.Rotation, Body->State.Position);
			Body->v_i = Body->GetSpatialVelocity();
		}
		else
		{
			UMBSJoint* Joint = Body->ParentJoint;
			if (!Joint) continue;

			UMBSRigidBody* Parent = Joint->ParentBody;
			Joint->X_p_i = Joint->GetTransformFromParent();

			FSpatialTransform X_parent_0 = Parent->X_0_i;
			Body->X_0_i = X_parent_0 * Joint->X_p_i;

			FSpatialVector vJ = Joint->S * Joint->qd;
			Body->v_i = Joint->X_p_i.Inverse().TransformMotion(Parent->v_i) + vJ;
		}
	}
}

void UMBSSolver::ComputeInverseDynamics()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			Body->a_i = FSpatialVector(FVector::ZeroVector, -Gravity);
		}
		else
		{
			UMBSJoint* Joint = Body->ParentJoint;
			UMBSRigidBody* Parent = Joint->ParentBody;

			FSpatialVector vJ = Joint->S * Joint->qd;
			Joint->c_J = vJ.CrossMotion(Body->v_i);

			FSpatialVector aParent = Joint->X_p_i.Inverse().TransformMotion(Parent->a_i);
			Body->a_i = aParent + Joint->S * Joint->qdd + Joint->c_J;
		}

		FSpatialVector fBias = Body->v_i.CrossForce(Body->I_i.Multiply(Body->v_i));
		FSpatialVector fExt = ComputeGravityWrench(Body);
		fExt.Top += Body->ExternalTorque;
		fExt.Bottom += Body->ExternalForce;

		Body->f_i = Body->I_i.Multiply(Body->a_i) + fBias - fExt;
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector fChild = Joint->X_p_i.TransformForce(Body->f_i);
		Parent->f_i += fChild;
	}

	for (UMBSJoint* Joint : Joints)
	{
		if (!Joint->ChildBody) continue;
		Joint->tau = FVector::DotProduct(Joint->S.Top, Joint->ChildBody->f_i.Top)
				   + FVector::DotProduct(Joint->S.Bottom, Joint->ChildBody->f_i.Bottom);
	}
}

void UMBSSolver::ComputeArticulatedBodyInertia()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		Body->IA_i = FArticulatedBodyInertia::FromSpatialInertia(Body->I_i);
		Body->pA_i = FSpatialVector::Zero();
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector S_local = Joint->S;

		FSpatialVector U_vec = Body->IA_i.Multiply(S_local);
		float D_scalar = S_local.Dot(U_vec);

		if (D_scalar < KINDA_SMALL_NUMBER)
		{
			D_scalar = KINDA_SMALL_NUMBER;
		}

		float FrictionTorque = Joint->ComputeFrictionTorque(Joint->qd);

		Joint->U = D_scalar;
		Joint->D = D_scalar;
		Joint->d_inv = 1.0f / D_scalar;

		FSpatialVector c_J = Body->v_i.CrossMotion(S_local * Joint->qd);
		FSpatialVector pA_local = Body->IA_i.Multiply(c_J) + Body->pA_i;

		float TorqueLimit = FMath::Min(Joint->MaxTorque, MaxJointTorque);
		float ClampedTau = FMath::Clamp(Joint->tau, -TorqueLimit, TorqueLimit);

		Joint->u = ClampedTau - FrictionTorque - S_local.Dot(pA_local);

		float InvD = Joint->d_inv;

		FArticulatedBodyInertia IA_plus = Body->IA_i;

		FVector U_top = U_vec.Top;
		FVector U_bot = U_vec.Bottom;

		FMatrix OuterTop(
			FVector(U_top.X * U_top.X, U_top.X * U_top.Y, U_top.X * U_top.Z),
			FVector(U_top.Y * U_top.X, U_top.Y * U_top.Y, U_top.Y * U_top.Z),
			FVector(U_top.Z * U_top.X, U_top.Z * U_top.Y, U_top.Z * U_top.Z),
			FVector::ZeroVector
		);
		FMatrix OuterBot(
			FVector(U_bot.X * U_bot.X, U_bot.X * U_bot.Y, U_bot.X * U_bot.Z),
			FVector(U_bot.Y * U_bot.X, U_bot.Y * U_bot.Y, U_bot.Y * U_bot.Z),
			FVector(U_bot.Z * U_bot.X, U_bot.Z * U_bot.Y, U_bot.Z * U_bot.Z),
			FVector::ZeroVector
		);

		IA_plus.Angular = IA_plus.Angular - OuterTop * InvD;
		IA_plus.Linear = IA_plus.Linear - OuterBot * InvD;

		FSpatialTransform X_joint = Joint->X_p_i;
		FSpatialTransform X_inv = X_joint.Inverse();

		FMatrix R = X_inv.Rotation.ToMatrix();
		FMatrix Rt = R.GetTransposed();
		FVector p = X_inv.Translation;

		FMatrix pcross(
			FVector(0, -p.Z, p.Y),
			FVector(p.Z, 0, -p.X),
			FVector(-p.Y, p.X, 0),
			FVector::ZeroVector
		);
		FMatrix pcross_t = pcross.GetTransposed();

		FArticulatedBodyInertia IA_parent;
		IA_parent.Angular = R * IA_plus.Angular * Rt + pcross * IA_plus.Linear * pcross_t;
		IA_parent.Linear = R * IA_plus.Linear * Rt;
		IA_parent.Coupling = R * IA_plus.Coupling * Rt - R * IA_plus.Linear * pcross_t;

		FSpatialVector pA_parent = X_inv.TransformForce(pA_local + IA_plus.Multiply(c_J));

		Parent->IA_i += IA_parent;
		Parent->pA_i += pA_parent;
	}
}

void UMBSSolver::ComputeForwardDynamics()
{
	ComputeKinematics();
	ComputeArticulatedBodyInertia();

	if (RootBody)
	{
		RootBody->a_i = FSpatialVector(FVector::ZeroVector, -Gravity);
		RootBody->State.AngularAcceleration = FVector::ZeroVector;
		RootBody->State.LinearAcceleration = -Gravity;
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector aParent = Joint->X_p_i.Inverse().TransformMotion(Parent->a_i);
		FSpatialVector c_J = Body->v_i.CrossMotion(Joint->S * Joint->qd);

		float FrictionTorque = Joint->ComputeFrictionTorque(Joint->qd);

		float TorqueLimit = FMath::Min(Joint->MaxTorque, MaxJointTorque);
		if (InternalState == EMBSSolverState::Emergency)
		{
			TorqueLimit *= 0.3f;
		}
		float tau_net = FMath::Clamp(Joint->tau, -TorqueLimit, TorqueLimit) - FrictionTorque;

		FSpatialVector U_vec = Body->IA_i.Multiply(Joint->S);
		float D_scalar = Joint->S.Dot(U_vec);
		if (D_scalar < KINDA_SMALL_NUMBER) D_scalar = KINDA_SMALL_NUMBER;

		FSpatialVector a_bias = aParent + c_J;
		FSpatialVector Ia_bias = Body->IA_i.Multiply(a_bias) + Body->pA_i;

		float s_ta = Joint->S.Dot(Ia_bias);
		float qdd_joint = 0.0f;

		qdd_joint = (tau_net - s_ta) / D_scalar;

		float MaxAccel = (Joint->JointType == EMBSJointType::Revolute)
			? MaxAngularAcceleration : MaxLinearAcceleration;
		if (InternalState == EMBSSolverState::Emergency)
		{
			MaxAccel *= 0.3f;
		}
		qdd_joint = FMath::Clamp(qdd_joint, -MaxAccel, MaxAccel);

		if (FMath::IsNaN(qdd_joint) || FMath::IsInf(qdd_joint))
		{
			qdd_joint = 0.0f;
		}

		Joint->qdd = qdd_joint;
		Joint->JointState.Acceleration = qdd_joint;

		Body->a_i = a_bias + Joint->S * qdd_joint;
		Body->State.AngularAcceleration = Body->a_i.Top;
		Body->State.LinearAcceleration = Body->a_i.Bottom;
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;

		FSpatialVector f_local = Body->IA_i.Multiply(Body->a_i) + Body->pA_i;
		Body->f_i = f_local;

		float ComputedTorque = Joint->S.Dot(f_local);
		ComputedTorque = FMath::Clamp(ComputedTorque, -MaxJointTorque, MaxJointTorque);
		Joint->JointState.Torque = ComputedTorque;
	}
}

void UMBSSolver::Integrate(float dt)
{
	switch (IntegratorType)
	{
	case EMBSIntegratorType::EulerExplicit:
		IntegrateEulerExplicit(dt);
		break;
	case EMBSIntegratorType::EulerSemiImplicit:
	default:
		IntegrateEulerSemiImplicit(dt);
		break;
	}
}

void UMBSSolver::IntegrateEulerExplicit(float dt)
{
	for (UMBSJoint* Joint : Joints)
	{
		float new_q = Joint->q + Joint->qd * dt;
		float new_qd = Joint->qd + Joint->qdd * dt;

		float MaxDelta = (Joint->JointType == EMBSJointType::Revolute)
			? MaxRotationDeltaPerSubstep : MaxPositionDeltaPerSubstep;

		float Delta = new_q - Joint->q;
		if (FMath::Abs(Delta) > MaxDelta)
		{
			new_q = Joint->q + FMath::Sign(Delta) * MaxDelta;
			new_qd = (new_q - Joint->q) / dt;
		}

		Joint->q = new_q;
		Joint->qd = new_qd;
		Joint->JointState.Position = new_q;
		Joint->JointState.Velocity = new_qd;
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			FVector NewLinVel = Body->State.LinearVelocity + Body->State.LinearAcceleration * dt;
			FVector NewAngVel = Body->State.AngularVelocity + Body->State.AngularAcceleration * dt;

			if (GlobalLinearDamping > 0.0f)
			{
				float DampingFactor = FMath::Max(0.0f, 1.0f - GlobalLinearDamping * dt);
				if (InternalState != EMBSSolverState::Stable)
				{
					DampingFactor *= 0.9f;
				}
				NewLinVel *= DampingFactor;
			}
			if (GlobalAngularDamping > 0.0f)
			{
				float DampingFactor = FMath::Max(0.0f, 1.0f - GlobalAngularDamping * dt);
				if (InternalState != EMBSSolverState::Stable)
				{
					DampingFactor *= 0.9f;
				}
				NewAngVel *= DampingFactor;
			}

			FVector NewPos = Body->State.Position + NewLinVel * dt;
			FQuat NewRot = Body->State.Rotation + FQuat(NewAngVel * 0.5f, 0.0f) * Body->State.Rotation * dt;
			NewRot.Normalize();

			FVector DeltaPos = NewPos - Body->PrevState.Position;
			if (DeltaPos.Size() > MaxPositionDeltaPerSubstep)
			{
				NewPos = Body->PrevState.Position + DeltaPos.GetSafeNormal() * MaxPositionDeltaPerSubstep;
				NewLinVel = (NewPos - Body->State.Position) / dt;
			}

			Body->State.Position = NewPos;
			Body->State.Rotation = NewRot;
			Body->State.LinearVelocity = NewLinVel;
			Body->State.AngularVelocity = NewAngVel;
		}
	}

	UpdateBodyTransformsFromState();
}

void UMBSSolver::IntegrateEulerSemiImplicit(float dt)
{
	for (UMBSJoint* Joint : Joints)
	{
		float new_qd = Joint->qd + Joint->qdd * dt;

		float MaxVel = Joint->MaxVelocity;
		if (InternalState != EMBSSolverState::Stable)
		{
			MaxVel *= 0.5f;
		}
		new_qd = FMath::Clamp(new_qd, -MaxVel, MaxVel);

		if (FMath::IsNaN(new_qd) || FMath::IsInf(new_qd))
		{
			new_qd = 0.0f;
		}

		float new_q = Joint->q + new_qd * dt;

		float MaxDelta = (Joint->JointType == EMBSJointType::Revolute)
			? MaxRotationDeltaPerSubstep : MaxPositionDeltaPerSubstep;
		float Delta = new_q - Joint->q;
		if (FMath::Abs(Delta) > MaxDelta)
		{
			new_q = Joint->q + FMath::Sign(Delta) * MaxDelta;
			new_qd = (new_q - Joint->q) / dt;
		}

		if (Joint->bEnableLimits)
		{
			float LowerRad = FMath::DegreesToRadians(Joint->LowerLimit);
			float UpperRad = FMath::DegreesToRadians(Joint->UpperLimit);

			if (Joint->JointType == EMBSJointType::Prismatic)
			{
				LowerRad = Joint->LowerLimit;
				UpperRad = Joint->UpperLimit;
			}

			if (new_q < LowerRad)
			{
				new_q = LowerRad;
				if (new_qd < 0) new_qd = 0;
			}
			else if (new_q > UpperRad)
			{
				new_q = UpperRad;
				if (new_qd > 0) new_qd = 0;
			}
		}

		Joint->q = new_q;
		Joint->qd = new_qd;
		Joint->JointState.Position = new_q;
		Joint->JointState.Velocity = new_qd;
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			FVector NewLinVel = Body->State.LinearVelocity + Body->State.LinearAcceleration * dt;
			FVector NewAngVel = Body->State.AngularVelocity + Body->State.AngularAcceleration * dt;

			float LinDamping = GlobalLinearDamping;
			float AngDamping = GlobalAngularDamping;
			if (InternalState == EMBSSolverState::Emergency)
			{
				LinDamping += 5.0f;
				AngDamping += 5.0f;
			}
			else if (InternalState == EMBSSolverState::Warning || InternalState == EMBSSolverState::Recovery)
			{
				LinDamping += 1.0f;
				AngDamping += 1.0f;
			}

			if (LinDamping > 0.0f)
			{
				NewLinVel *= FMath::Max(0.0f, 1.0f - LinDamping * dt);
			}
			if (AngDamping > 0.0f)
			{
				NewAngVel *= FMath::Max(0.0f, 1.0f - AngDamping * dt);
			}

			float LinSpeed = NewLinVel.Size();
			if (LinSpeed > MaxLinearVelocityPerStep)
			{
				NewLinVel *= MaxLinearVelocityPerStep / LinSpeed;
			}
			float AngSpeed = NewAngVel.Size();
			if (AngSpeed > MaxAngularVelocityPerStep)
			{
				NewAngVel *= MaxAngularVelocityPerStep / AngSpeed;
			}

			if (NewLinVel.ContainsNaN() || NewLinVel.ContainsInfinity())
			{
				NewLinVel = FVector::ZeroVector;
			}
			if (NewAngVel.ContainsNaN() || NewAngVel.ContainsInfinity())
			{
				NewAngVel = FVector::ZeroVector;
			}

			FVector NewPos = Body->State.Position + NewLinVel * dt;
			FQuat NewRot = Body->State.Rotation + FQuat(NewAngVel * 0.5f, 0.0f) * Body->State.Rotation * dt;
			NewRot.Normalize();

			FVector DeltaPos = NewPos - Body->PrevState.Position;
			if (DeltaPos.Size() > MaxPositionDeltaPerSubstep)
			{
				NewPos = Body->PrevState.Position + DeltaPos.GetSafeNormal() * MaxPositionDeltaPerSubstep;
				NewLinVel = (NewPos - Body->State.Position) / dt;
			}

			Body->State.Position = NewPos;
			Body->State.Rotation = NewRot;
			Body->State.LinearVelocity = NewLinVel;
			Body->State.AngularVelocity = NewAngVel;
		}
	}

	UpdateBodyTransformsFromState();
}

void UMBSSolver::UpdateBodyTransformsFromState()
{
	if (!RootBody) return;

	RootBody->X_0_i = FSpatialTransform(RootBody->State.Rotation, RootBody->State.Position);

	TArray<UMBSRigidBody*> Queue;
	Queue.Add(RootBody);

	while (Queue.Num() > 0)
	{
		UMBSRigidBody* Current = Queue[0];
		Queue.RemoveAt(0);

		for (UMBSJoint* ChildJoint : Current->ChildJoints)
		{
			if (!ChildJoint || !ChildJoint->ChildBody) continue;

			UMBSRigidBody* Child = ChildJoint->ChildBody;

			ChildJoint->X_p_i = ChildJoint->GetTransformFromParent();
			Child->X_0_i = Current->X_0_i * ChildJoint->X_p_i;

			Child->State.Position = Child->X_0_i.Translation;
			Child->State.Rotation = Child->X_0_i.Rotation;

			FSpatialVector vJ = ChildJoint->S * ChildJoint->qd;
			Child->v_i = ChildJoint->X_p_i.Inverse().TransformMotion(Current->v_i) + vJ;

			Child->State.AngularVelocity = Child->v_i.Top;
			Child->State.LinearVelocity = Child->v_i.Bottom;

			Queue.Add(Child);
		}
	}
}

FSpatialVector UMBSSolver::ComputeGravityWrench(const UMBSRigidBody* Body) const
{
	FSpatialVector Result;
	Result.Bottom = Body->Mass * Gravity;
	Result.Top = FVector::CrossProduct(Body->CenterOfMass, Result.Bottom);
	return Result;
}

void UMBSSolver::SetJointTorqueByName(FName JointName, float Torque)
{
	UMBSJoint* Joint = GetJointByName(JointName);
	if (Joint)
	{
		float TorqueLimit = FMath::Min(Joint->MaxTorque, MaxJointTorque);
		Torque = FMath::Clamp(Torque, -TorqueLimit, TorqueLimit);
		Joint->SetJointTorque(Torque);
	}
}

float UMBSSolver::GetJointPositionByName(FName JointName) const
{
	UMBSJoint* Joint = GetJointByName(JointName);
	if (Joint)
	{
		return Joint->GetJointPosition();
	}
	return 0.0f;
}

UMBSRigidBody* UMBSSolver::GetBodyByName(FName InName) const
{
	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body && Body->BodyName == InName)
		{
			return Body;
		}
	}
	return nullptr;
}

UMBSJoint* UMBSSolver::GetJointByName(FName InName) const
{
	for (UMBSJoint* Joint : Joints)
	{
		if (Joint && Joint->JointName == InName)
		{
			return Joint;
		}
	}
	return nullptr;
}

void UMBSSolver::ForwardDynamics()
{
	ComputeForwardDynamics();
}

void UMBSSolver::InverseDynamics()
{
	ComputeInverseDynamics();
}
