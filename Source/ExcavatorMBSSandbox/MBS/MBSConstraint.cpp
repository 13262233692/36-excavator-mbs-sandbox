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

	float ForceMag = Stiffness * PosError + Damping * VelError;

	if (bIsActuated)
	{
		ForceMag = FMath::Clamp(ForceMag, -MaxForce, MaxForce);
	}

	ConstraintState.PositionError = PosError;
	ConstraintState.VelocityError = VelError;
	ConstraintState.AppliedForce = ForceMag;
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

	FVector ForceOnB = Dir * ConstraintState.AppliedForce;
	FVector ForceOnA = -ForceOnB;

	BodyA->AddForceAtPoint(ForceOnA, WorldA);
	BodyB->AddForceAtPoint(ForceOnB, WorldB);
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

	float ClampedLength = FMath::Clamp(CurrentLength, MinLength, MaxLength);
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

	float ForceMag = 0.0f;

	if (bIsActuated)
	{
		float HydraulicForce = CurrentPressure * PistonArea;
		float DampingForce = Damping * VelError;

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
			ForceMag = Stiffness * (MinLength - CurrentLength);
		}
		else if (CurrentLength >= MaxLength && ForceMag > 0)
		{
			ForceMag = -Stiffness * (CurrentLength - MaxLength);
		}

		ForceMag = FMath::Clamp(ForceMag, -MaxForce, MaxForce);
	}
	else
	{
		ForceMag = Stiffness * LengthError + Damping * VelError;
	}

	ConstraintState.PositionError = LengthError;
	ConstraintState.VelocityError = VelError;
	ConstraintState.AppliedForce = ForceMag;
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

	float NetTorque = DrumTorque - CableTension * DrumRadius - FrictionTorque;
	float AngAccel = NetTorque / DrumInertia;

	DrumAngularVelocity += AngAccel * DeltaTime;
	DrumAngularPosition += DrumAngularVelocity * DeltaTime;
}

void UMBSCablePulleySystem::ComputeForces()
{
	float CurrentLength = ComputeCableLength();
	float CurrentVelocity = ComputeCableVelocity();

	float Stretch = CurrentLength - CableTotalLength;
	if (Stretch < 0.0f) Stretch = 0.0f;

	float Tension = CableStiffness * Stretch + CableDamping * CurrentVelocity;
	Tension = FMath::Max(0.0f, Tension);

	CableTension = Tension / (float)MechanicalAdvantage;

	ConstraintState.PositionError = Stretch;
	ConstraintState.VelocityError = CurrentVelocity;
	ConstraintState.AppliedForce = CableTension;
}

void UMBSCablePulleySystem::ApplyForces()
{
	if (Pulleys.Num() < 2) return;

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

		FVector ForceOn0 = Dir * CableTension;
		FVector ForceOn1 = -Dir * CableTension;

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
