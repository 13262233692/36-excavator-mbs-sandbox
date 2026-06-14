#include "MBSConstraint.h"
#include "MBSRigidBody.h"

UMBSConstraint::UMBSConstraint()
{
	ConstraintName = NAME_None;
	ConstraintType = EMBSConstraintType::Distance;
	Stiffness = 1000000.0f;
	Damping = 10000.0f;
	bIsActuated = false;
	MaxForce = 500000.0f;
	DesiredLength = 0.0f;
	DesiredVelocity = 0.0f;
	BodyA = nullptr;
	BodyB = nullptr;
	AnchorOnA = FVector::ZeroVector;
	AnchorOnB = FVector::ZeroVector;
	ConstraintIndex = -1;
	ForceRampingTime = 0.03f;
	AbsoluteMaxForce = 5000000.0f;
	SoftnessVelocityThreshold = 200.0f;
	MinStiffnessRatio = 0.1f;
	EmergencyStiffnessMultiplier = 0.2f;
	EmergencyDampingMultiplier = 5.0f;
	bIsInEmergencyMode = false;
	PreviousAppliedForce = 0.0f;
}

float UMBSConstraint::ComputeLength() const
{
	if (!BodyA || !BodyB) return 0.0f;

	FVector WorldA, WorldB;
	BodyA->TransformFromLocalToWorld(AnchorOnA, WorldA);
	BodyB->TransformFromLocalToWorld(AnchorOnB, WorldB);

	return FVector::Distance(WorldA, WorldB);
}

float UMBSConstraint::ComputeVelocity() const
{
	if (!BodyA || !BodyB) return 0.0f;

	FVector WorldA, WorldB;
	BodyA->TransformFromLocalToWorld(AnchorOnA, WorldA);
	BodyB->TransformFromLocalToWorld(AnchorOnB, WorldB);

	FVector Dir = WorldB - WorldA;
	float Len = Dir.Size();
	if (Len < KINDA_SMALL_NUMBER) return 0.0f;
	Dir /= Len;

	FVector VelA = BodyA->State.LinearVelocity + FVector::CrossProduct(BodyA->State.AngularVelocity, WorldA - BodyA->State.Position);
	FVector VelB = BodyB->State.LinearVelocity + FVector::CrossProduct(BodyB->State.AngularVelocity, WorldB - BodyB->State.Position);

	return FVector::DotProduct(VelB - VelA, Dir);
}

float UMBSConstraint::GetCurrentLength() const
{
	return ComputeLength();
}

float UMBSConstraint::GetCurrentVelocity() const
{
	return ComputeVelocity();
}

void UMBSConstraint::ComputeForces()
{
	float CurrentLength = ComputeLength();
	float CurrentVelocity = ComputeVelocity();

	float TargetLen = bIsActuated ? DesiredLength : CurrentLength;
	float TargetVel = bIsActuated ? DesiredVelocity : 0.0f;

	float PosError = TargetLen - CurrentLength;
	float VelError = TargetVel - CurrentVelocity;

	float AbsVelError = FMath::Abs(VelError);
	float EffStiffness = ComputeAdaptiveStiffness(AbsVelError);
	float EffDamping = ComputeAdaptiveDamping(AbsVelError);

	float RawForce = EffStiffness * PosError + EffDamping * VelError;
	float SafeRawForce = SanitizeForceValue(RawForce);

	float ForceLimit = bIsActuated ? FMath::Min(MaxForce, AbsoluteMaxForce) : AbsoluteMaxForce;
	float ClampedForce = FMath::Clamp(SafeRawForce, -ForceLimit, ForceLimit);

	ConstraintState.RawUnclampedForce = SafeRawForce;
	ConstraintState.EffectiveStiffness = EffStiffness;
	ConstraintState.EffectiveDamping = EffDamping;
	ConstraintState.bWasClamped = (SafeRawForce != ClampedForce);
	ConstraintState.PositionError = PosError;
	ConstraintState.VelocityError = VelError;
	ConstraintState.AppliedForce = ClampedForce;
}

void UMBSConstraint::ApplyForces()
{
	if (!BodyA || !BodyB) return;

	FVector WorldA, WorldB;
	BodyA->TransformFromLocalToWorld(AnchorOnA, WorldA);
	BodyB->TransformFromLocalToWorld(AnchorOnB, WorldB);

	FVector Dir = WorldB - WorldA;
	float Len = Dir.Size();
	if (Len < KINDA_SMALL_NUMBER) return;
	Dir /= Len;

	float SafeForce = SanitizeForceValue(ConstraintState.AppliedForce);
	FVector ForceOnB = Dir * SafeForce;
	FVector ForceOnA = -ForceOnB;

	if (!ForceOnA.ContainsNaN() && !ForceOnB.ContainsNaN())
	{
		BodyA->AddForceAtPoint(ForceOnA, WorldA);
		BodyB->AddForceAtPoint(ForceOnB, WorldB);
	}
}

void UMBSConstraint::SetEmergencyMode(bool bEmergency)
{
	bIsInEmergencyMode = bEmergency;
}

void UMBSConstraint::ResetRamping()
{
	PreviousAppliedForce = 0.0f;
}

void UMBSConstraint::UpdateStabilityParams(float DeltaTime)
{
}

float UMBSConstraint::RampForce(float TargetForce, float DeltaTime)
{
	if (ForceRampingTime <= KINDA_SMALL_NUMBER || DeltaTime <= KINDA_SMALL_NUMBER)
	{
		PreviousAppliedForce = TargetForce;
		return TargetForce;
	}

	float MaxChangePerStep = (AbsoluteMaxForce * DeltaTime) / ForceRampingTime;
	float Diff = TargetForce - PreviousAppliedForce;

	if (FMath::Abs(Diff) <= MaxChangePerStep)
	{
		PreviousAppliedForce = TargetForce;
	}
	else
	{
		PreviousAppliedForce += FMath::Sign(Diff) * MaxChangePerStep;
	}

	return PreviousAppliedForce;
}

float UMBSConstraint::ComputeAdaptiveStiffness(float VelocityErrorMagnitude) const
{
	float BaseStiffness = Stiffness;

	if (bIsInEmergencyMode)
	{
		BaseStiffness *= EmergencyStiffnessMultiplier;
	}

	if (VelocityErrorMagnitude > SoftnessVelocityThreshold)
	{
		float OverRatio = (VelocityErrorMagnitude - SoftnessVelocityThreshold) / SoftnessVelocityThreshold;
		float SoftnessFactor = 1.0f - FMath::Clamp(OverRatio, 0.0f, 1.0f - MinStiffnessRatio);
		BaseStiffness *= FMath::Max(SoftnessFactor, MinStiffnessRatio);
	}

	return FMath::Max(BaseStiffness, 1.0f);
}

float UMBSConstraint::ComputeAdaptiveDamping(float VelocityErrorMagnitude) const
{
	float BaseDamping = Damping;

	if (bIsInEmergencyMode)
	{
		BaseDamping *= EmergencyDampingMultiplier;
	}

	if (VelocityErrorMagnitude > SoftnessVelocityThreshold)
	{
		float BoostFactor = 1.0f + FMath::Min((VelocityErrorMagnitude / SoftnessVelocityThreshold) - 1.0f, 2.0f);
		BaseDamping *= BoostFactor;
	}

	return BaseDamping;
}

float UMBSConstraint::SanitizeForceValue(float Force) const
{
	if (!FMath::IsFinite(Force))
	{
		return 0.0f;
	}
	return FMath::Clamp(Force, -AbsoluteMaxForce, AbsoluteMaxForce);
}

UMBSHydraulicCylinder::UMBSHydraulicCylinder()
{
	ConstraintType = EMBSConstraintType::LinearActuator;
	MinLength = 100.0f;
	MaxLength = 300.0f;
	PistonArea = 0.01f;
	MaxPressure = 35000000.0f;
	CurrentPressure = 0.0f;
	RodDiameterRatio = 0.5f;
	TargetLength = 0.0f;
}

float UMBSHydraulicCylinder::GetPistonSideForce() const
{
	return CurrentPressure * PistonArea;
}

float UMBSHydraulicCylinder::GetRodSideForce() const
{
	float RodArea = PistonArea * (1.0f - RodDiameterRatio * RodDiameterRatio);
	return CurrentPressure * RodArea;
}

float UMBSHydraulicCylinder::GetExtensionRatio() const
{
	float Range = MaxLength - MinLength;
	if (Range < KINDA_SMALL_NUMBER) return 0.0f;
	return (GetCurrentLength() - MinLength) / Range;
}

void UMBSHydraulicCylinder::SetFlowRate(float FlowRate)
{
	float EffectiveArea = PistonArea * 10000.0f;
	if (FMath::Abs(EffectiveArea) < KINDA_SMALL_NUMBER) return;
	DesiredVelocity = FlowRate / EffectiveArea;
}

void UMBSHydraulicCylinder::ComputeForces()
{
	float CurrentLength = ComputeLength();
	float CurrentVelocity = ComputeVelocity();

	float LengthError = 0.0f;

	if (CurrentLength < MinLength)
	{
		LengthError = MinLength - CurrentLength;
	}
	else if (CurrentLength > MaxLength)
	{
		LengthError = MaxLength - CurrentLength;
	}

	float TargetVel = bIsActuated ? DesiredVelocity : 0.0f;
	float VelError = TargetVel - CurrentVelocity;
	float AbsVelError = FMath::Abs(VelError);

	float EffStiffness = ComputeAdaptiveStiffness(AbsVelError);
	float EffDamping = ComputeAdaptiveDamping(AbsVelError);

	float ForceMag = 0.0f;

	if (bIsActuated)
	{
		float HydraulicForce = CurrentPressure * PistonArea;
		float DampingForce = EffDamping * VelError;

		if (DesiredVelocity > 0)
		{
			ForceMag = HydraulicForce + DampingForce;
		}
		else if (DesiredVelocity < 0)
		{
			float RodArea = PistonArea * (1.0f - RodDiameterRatio * RodDiameterRatio);
			ForceMag = -CurrentPressure * RodArea + DampingForce;
		}
		else
		{
			ForceMag = DampingForce;
		}

		if (CurrentLength <= MinLength && ForceMag < 0)
		{
			ForceMag = EffStiffness * (MinLength - CurrentLength) + EffDamping * FMath::Max(0.0f, -CurrentVelocity);
		}
		else if (CurrentLength >= MaxLength && ForceMag > 0)
		{
			ForceMag = -EffStiffness * (CurrentLength - MaxLength) + EffDamping * FMath::Min(0.0f, -CurrentVelocity);
		}
	}
	else
	{
		ForceMag = EffStiffness * LengthError + EffDamping * VelError;
	}

	float SafeRawForce = SanitizeForceValue(ForceMag);
	float ForceLimit = bIsActuated ? FMath::Min(MaxForce, AbsoluteMaxForce) : AbsoluteMaxForce;
	float ClampedForce = FMath::Clamp(SafeRawForce, -ForceLimit, ForceLimit);

	ConstraintState.RawUnclampedForce = SafeRawForce;
	ConstraintState.EffectiveStiffness = EffStiffness;
	ConstraintState.EffectiveDamping = EffDamping;
	ConstraintState.bWasClamped = (SafeRawForce != ClampedForce);
	ConstraintState.PositionError = LengthError;
	ConstraintState.VelocityError = VelError;
	ConstraintState.AppliedForce = ClampedForce;
}

UMBSCablePulleySystem::UMBSCablePulleySystem()
{
	ConstraintType = EMBSConstraintType::CablePulley;
	CableTotalLength = 1000.0f;
	CableStiffness = 10000000.0f;
	CableDamping = 50000.0f;
	CableDiameter = 10.0f;
	CableDensity = 7850.0f;
	MechanicalAdvantage = 1;
	DrumRadius = 200.0f;
	DrumAngularPosition = 0.0f;
	DrumAngularVelocity = 0.0f;
	DrumTorque = 0.0f;
	DrumInertia = 100.0f;
	DrumCoulombFriction = 100.0f;
	CableTension = 0.0f;
	MaxCableTension = 2000000.0f;
	CableSoftnessVelocityThreshold = 500.0f;
	CableMinStiffnessRatio = 0.05f;
}

float UMBSCablePulleySystem::ComputeCableLength() const
{
	float TotalLength = 0.0f;

	for (int32 i = 0; i < Pulleys.Num() - 1; i++)
	{
		FVector Pos0 = GetPulleyWorldPosition(Pulleys[i]);
		FVector Pos1 = GetPulleyWorldPosition(Pulleys[i + 1]);
		TotalLength += FVector::Distance(Pos0, Pos1);
	}

	float WrappedLength = DrumAngularPosition * DrumRadius;
	TotalLength += WrappedLength;

	return TotalLength;
}

float UMBSCablePulleySystem::ComputeCableVelocity() const
{
	float TotalVelocity = 0.0f;

	for (int32 i = 0; i < Pulleys.Num() - 1; i++)
	{
		const FMBSPulley& Pulley0 = Pulleys[i];
		const FMBSPulley& Pulley1 = Pulleys[i + 1];

		FVector Pos0 = GetPulleyWorldPosition(Pulley0);
		FVector Pos1 = GetPulleyWorldPosition(Pulley1);

		FVector Dir = Pos1 - Pos0;
		float Len = Dir.Size();
		if (Len < KINDA_SMALL_NUMBER) continue;
		Dir /= Len;

		FVector Vel0 = FVector::ZeroVector;
		FVector Vel1 = FVector::ZeroVector;

		if (Pulley0.AttachedBody)
		{
			Vel0 = Pulley0.AttachedBody->State.LinearVelocity +
				   FVector::CrossProduct(Pulley0.AttachedBody->State.AngularVelocity,
										 Pos0 - Pulley0.AttachedBody->State.Position);
		}
		if (Pulley1.AttachedBody)
		{
			Vel1 = Pulley1.AttachedBody->State.LinearVelocity +
				   FVector::CrossProduct(Pulley1.AttachedBody->State.AngularVelocity,
										 Pos1 - Pulley1.AttachedBody->State.Position);
		}

		TotalVelocity += FVector::DotProduct(Vel1 - Vel0, Dir);
	}

	TotalVelocity += DrumAngularVelocity * DrumRadius;

	return TotalVelocity;
}

float UMBSCablePulleySystem::GetCableTension() const
{
	return CableTension;
}

void UMBSCablePulleySystem::SetDrumTorque(float InTorque)
{
	DrumTorque = InTorque;
}

void UMBSCablePulleySystem::UpdateDrumDynamics(float DeltaTime)
{
	float FrictionTorque = 0.0f;
	if (FMath::Abs(DrumAngularVelocity) > KINDA_SMALL_NUMBER)
	{
		FrictionTorque = FMath::Sign(DrumAngularVelocity) * DrumCoulombFriction;
	}
	else
	{
		FrictionTorque = FMath::Clamp(DrumTorque, -DrumCoulombFriction, DrumCoulombFriction);
	}

	float SafeTension = FMath::IsFinite(CableTension) ? FMath::Clamp(CableTension, 0.0f, MaxCableTension) : 0.0f;
	float NetTorque = DrumTorque - SafeTension * DrumRadius - FrictionTorque;

	if (!FMath::IsFinite(NetTorque))
	{
		NetTorque = 0.0f;
		DrumAngularVelocity *= 0.5f;
	}

	float AngAccel = NetTorque / FMath::Max(DrumInertia, 0.001f);

	const float MaxAngAccel = 5000.0f;
	AngAccel = FMath::Clamp(AngAccel, -MaxAngAccel, MaxAngAccel);

	DrumAngularVelocity += AngAccel * DeltaTime;

	const float MaxAngVel = 100.0f;
	DrumAngularVelocity = FMath::Clamp(DrumAngularVelocity, -MaxAngVel, MaxAngVel);

	DrumAngularPosition += DrumAngularVelocity * DeltaTime;
}

void UMBSCablePulleySystem::ComputeForces()
{
	float CurrentLength = ComputeCableLength();
	float CurrentVelocity = ComputeCableVelocity();

	float Stretch = CurrentLength - CableTotalLength;
	if (Stretch < 0.0f) Stretch = 0.0f;

	float AbsVel = FMath::Abs(CurrentVelocity);

	float EffStiffness = CableStiffness;
	float EffDamping = CableDamping;

	if (bIsInEmergencyMode)
	{
		EffStiffness *= EmergencyStiffnessMultiplier;
		EffDamping *= EmergencyDampingMultiplier;
	}

	if (AbsVel > CableSoftnessVelocityThreshold)
	{
		float OverRatio = (AbsVel - CableSoftnessVelocityThreshold) / CableSoftnessVelocityThreshold;
		float SoftnessFactor = 1.0f - FMath::Clamp(OverRatio, 0.0f, 1.0f - CableMinStiffnessRatio);
		EffStiffness *= FMath::Max(SoftnessFactor, CableMinStiffnessRatio);

		float DampingBoost = 1.0f + FMath::Min(OverRatio, 3.0f);
		EffDamping *= DampingBoost;
	}

	float RawTension = EffStiffness * Stretch + EffDamping * FMath::Max(0.0f, CurrentVelocity);
	RawTension = FMath::Max(0.0f, RawTension);

	if (!FMath::IsFinite(RawTension))
	{
		RawTension = 0.0f;
	}

	float SafeTension = FMath::Clamp(RawTension, 0.0f, MaxCableTension);
	float FinalTension = SafeTension / FMath::Max((float)MechanicalAdvantage, 1.0f);

	ConstraintState.RawUnclampedForce = RawTension;
	ConstraintState.EffectiveStiffness = EffStiffness;
	ConstraintState.EffectiveDamping = EffDamping;
	ConstraintState.bWasClamped = (RawTension > MaxCableTension);
	ConstraintState.PositionError = Stretch;
	ConstraintState.VelocityError = CurrentVelocity;
	ConstraintState.AppliedForce = FinalTension;

	CableTension = FinalTension;
}

void UMBSCablePulleySystem::ApplyForces()
{
	if (Pulleys.Num() < 2) return;

	float SafeTension = SanitizeForceValue(CableTension);

	for (int32 i = 0; i < Pulleys.Num() - 1; i++)
	{
		const FMBSPulley& Pulley0 = Pulleys[i];
		const FMBSPulley& Pulley1 = Pulleys[i + 1];

		FVector Pos0 = GetPulleyWorldPosition(Pulley0);
		FVector Pos1 = GetPulleyWorldPosition(Pulley1);

		FVector Dir = Pos1 - Pos0;
		float Len = Dir.Size();
		if (Len < KINDA_SMALL_NUMBER) continue;
		Dir /= Len;

		FVector ForceOn0 = Dir * SafeTension;
		FVector ForceOn1 = -Dir * SafeTension;

		if (ForceOn0.ContainsNaN() || ForceOn1.ContainsNaN())
		{
			continue;
		}

		if (Pulley0.AttachedBody)
		{
			Pulley0.AttachedBody->AddForceAtPoint(ForceOn0, Pos0);
		}
		if (Pulley1.AttachedBody)
		{
			Pulley1.AttachedBody->AddForceAtPoint(ForceOn1, Pos1);
		}
	}
}

FVector UMBSCablePulleySystem::GetPulleyWorldPosition(const FMBSPulley& Pulley) const
{
	if (Pulley.AttachedBody)
	{
		FVector WorldPos;
		Pulley.AttachedBody->TransformFromLocalToWorld(Pulley.AnchorPoint, WorldPos);
		return WorldPos;
	}
	return Pulley.AnchorPoint;
}
