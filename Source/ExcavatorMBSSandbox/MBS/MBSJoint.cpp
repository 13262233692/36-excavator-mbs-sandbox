#include "MBSJoint.h"
#include "MBSRigidBody.h"

UMBSJoint::UMBSJoint()
{
	JointName = NAME_None;
	JointType = EMBSJointType::Fixed;
	JointAxis = EMBSJointAxis::Z;
	AnchorOnParent = FVector::ZeroVector;
	AnchorOnChild = FVector::ZeroVector;
	RotationOffset = FRotator::ZeroRotator;
	bEnableLimits = false;
	LowerLimit = -180.0f;
	UpperLimit = 180.0f;
	CoulombFrictionTorque = 0.0f;
	ViscousFrictionCoeff = 0.0f;
	MaxTorque = 100000.0f;
	MaxVelocity = 2.0f;
	TorqueRampingTime = 0.05f;
	AbsoluteMaxTorque = 5000000.0f;
	EmergencyTorqueMultiplier = 0.3f;
	EmergencyFrictionMultiplier = 3.0f;
	EmergencyVelocityMultiplier = 0.5f;
	VelocitySoftLimitRatio = 0.9f;
	StaticFrictionMultiplier = 1.5f;
	bIsInEmergencyMode = false;
	PreviousAppliedTorque = 0.0f;
	JointIndex = -1;
	q = 0.0f;
	qd = 0.0f;
	qdd = 0.0f;
	tau = 0.0f;
	U = 0.0f;
	D = 1.0f;
	u = 0.0f;
	d_inv = 1.0f;
}

FVector UMBSJoint::GetJointAxisVector() const
{
	switch (JointAxis)
	{
	case EMBSJointAxis::X:	return FVector(1, 0, 0);
	case EMBSJointAxis::Y:	return FVector(0, 1, 0);
	case EMBSJointAxis::Z:	return FVector(0, 0, 1);
	default:				return FVector(0, 0, 1);
	}
}

FSpatialVector UMBSJoint::GetMotionSubspace() const
{
	return FSpatialVector::Zero();
}

FSpatialTransform UMBSJoint::GetJointTransform(float Position) const
{
	return FSpatialTransform::Identity();
}

FSpatialTransform UMBSJoint::GetTransformFromParent() const
{
	FSpatialTransform RotOffset(RotationOffset.Quaternion(), FVector::ZeroVector);
	FSpatialTransform TransOffset(FQuat::Identity, AnchorOnParent);
	return TransOffset * RotOffset * GetJointTransform(JointState.Position);
}

void UMBSJoint::SetJointPosition(float InPosition)
{
	JointState.Position = InPosition;
	q = InPosition;
}

void UMBSJoint::SetJointVelocity(float InVelocity)
{
	JointState.Velocity = InVelocity;
	qd = InVelocity;
}

void UMBSJoint::SetJointTorque(float InTorque)
{
	float EffectiveMaxTorque = MaxTorque;
	if (bIsInEmergencyMode)
	{
		EffectiveMaxTorque *= EmergencyTorqueMultiplier;
	}
	EffectiveMaxTorque = FMath::Min(EffectiveMaxTorque, AbsoluteMaxTorque);

	InTorque = SanitizeTorqueValue(InTorque);
	InTorque = FMath::Clamp(InTorque, -EffectiveMaxTorque, EffectiveMaxTorque);

	JointState.Torque = InTorque;
	tau = InTorque;
}

float UMBSJoint::ComputeFrictionTorque(float Velocity) const
{
	float FrictionTorque = 0.0f;
	float EffCoulomb = CoulombFrictionTorque;
	float EffViscous = ViscousFrictionCoeff;

	if (bIsInEmergencyMode)
	{
		EffCoulomb *= EmergencyFrictionMultiplier;
		EffViscous *= EmergencyFrictionMultiplier;
	}

	if (FMath::Abs(Velocity) > KINDA_SMALL_NUMBER)
	{
		float Sign = FMath::Sign(Velocity);
		FrictionTorque = Sign * EffCoulomb + EffViscous * Velocity;
	}
	else
	{
		float StaticFriction = EffCoulomb * StaticFrictionMultiplier;
		FrictionTorque = FMath::Clamp(tau, -StaticFriction, StaticFriction);
	}

	return FrictionTorque;
}

void UMBSJoint::ApplyJointLimits()
{
	if (!bEnableLimits) return;

	float SoftLimitMargin = (UpperLimit - LowerLimit) * (1.0f - VelocitySoftLimitRatio);
	float SoftLower = LowerLimit + SoftLimitMargin;
	float SoftUpper = UpperLimit - SoftLimitMargin;

	if (JointState.Position < LowerLimit)
	{
		JointState.Position = LowerLimit;
		if (JointState.Velocity < 0)
		{
			JointState.Velocity = 0;
		}
	}
	else if (JointState.Position > UpperLimit)
	{
		JointState.Position = UpperLimit;
		if (JointState.Velocity > 0)
		{
			JointState.Velocity = 0;
		}
	}
	else if (JointState.Position < SoftLower && JointState.Velocity < 0)
	{
		float SoftRatio = (SoftLower - JointState.Position) / FMath::Max(SoftLimitMargin, KINDA_SMALL_NUMBER);
		JointState.Velocity *= (1.0f - SoftRatio * 0.8f);
	}
	else if (JointState.Position > SoftUpper && JointState.Velocity > 0)
	{
		float SoftRatio = (JointState.Position - SoftUpper) / FMath::Max(SoftLimitMargin, KINDA_SMALL_NUMBER);
		JointState.Velocity *= (1.0f - SoftRatio * 0.8f);
	}
}

void UMBSJoint::SetEmergencyMode(bool bEmergency)
{
	bIsInEmergencyMode = bEmergency;
}

void UMBSJoint::ResetRamping()
{
	PreviousAppliedTorque = 0.0f;
}

void UMBSJoint::UpdateStability(float DeltaTime)
{
	ApplyVelocitySoftClamp();
}

float UMBSJoint::RampTorque(float TargetTorque, float DeltaTime)
{
	if (TorqueRampingTime <= KINDA_SMALL_NUMBER || DeltaTime <= KINDA_SMALL_NUMBER)
	{
		PreviousAppliedTorque = TargetTorque;
		return TargetTorque;
	}

	float EffectiveMaxTorque = bIsInEmergencyMode
		? FMath::Min(MaxTorque * EmergencyTorqueMultiplier, AbsoluteMaxTorque)
		: FMath::Min(MaxTorque, AbsoluteMaxTorque);

	float MaxChangePerStep = (EffectiveMaxTorque * DeltaTime) / TorqueRampingTime;
	float Diff = TargetTorque - PreviousAppliedTorque;

	if (FMath::Abs(Diff) <= MaxChangePerStep)
	{
		PreviousAppliedTorque = TargetTorque;
	}
	else
	{
		PreviousAppliedTorque += FMath::Sign(Diff) * MaxChangePerStep;
	}

	return PreviousAppliedTorque;
}

float UMBSJoint::SanitizeTorqueValue(float Torque) const
{
	if (!FMath::IsFinite(Torque))
	{
		return 0.0f;
	}
	return FMath::Clamp(Torque, -AbsoluteMaxTorque, AbsoluteMaxTorque);
}

void UMBSJoint::ApplyVelocitySoftClamp()
{
	float EffectiveMaxVel = MaxVelocity;
	if (bIsInEmergencyMode)
	{
		EffectiveMaxVel *= EmergencyVelocityMultiplier;
	}

	float SoftVelLimit = EffectiveMaxVel * VelocitySoftLimitRatio;
	float AbsVel = FMath::Abs(JointState.Velocity);

	if (AbsVel > EffectiveMaxVel)
	{
		JointState.Velocity = FMath::Sign(JointState.Velocity) * EffectiveMaxVel;
	}
	else if (AbsVel > SoftVelLimit)
	{
		float OverRatio = (AbsVel - SoftVelLimit) / FMath::Max(EffectiveMaxVel - SoftVelLimit, KINDA_SMALL_NUMBER);
		float DampingFactor = 1.0f - OverRatio * 0.9f;
		JointState.Velocity *= DampingFactor;
	}

	qd = JointState.Velocity;
}

UMBSRevoluteJoint::UMBSRevoluteJoint()
{
	JointType = EMBSJointType::Revolute;
}

FSpatialVector UMBSRevoluteJoint::GetMotionSubspace() const
{
	FVector Axis = GetJointAxisVector();
	return FSpatialVector(Axis, FVector::ZeroVector);
}

FSpatialTransform UMBSRevoluteJoint::GetJointTransform(float Position) const
{
	FVector Axis = GetJointAxisVector();
	FQuat Rot = FQuat(Axis, FMath::DegreesToRadians(Position));
	return FSpatialTransform(Rot, FVector::ZeroVector);
}

UMBSPrismaticJoint::UMBSPrismaticJoint()
{
	JointType = EMBSJointType::Prismatic;
}

FSpatialVector UMBSPrismaticJoint::GetMotionSubspace() const
{
	FVector Axis = GetJointAxisVector();
	return FSpatialVector(FVector::ZeroVector, Axis);
}

FSpatialTransform UMBSPrismaticJoint::GetJointTransform(float Position) const
{
	FVector Axis = GetJointAxisVector();
	return FSpatialTransform(FQuat::Identity, Axis * Position);
}

UMBSFixedJoint::UMBSFixedJoint()
{
	JointType = EMBSJointType::Fixed;
}

FSpatialVector UMBSFixedJoint::GetMotionSubspace() const
{
	return FSpatialVector::Zero();
}

FSpatialTransform UMBSFixedJoint::GetJointTransform(float Position) const
{
	return FSpatialTransform::Identity();
}

UMBSSphericalJoint::UMBSSphericalJoint()
{
	JointType = EMBSJointType::Spherical;
}

FSpatialVector UMBSSphericalJoint::GetMotionSubspace() const
{
	return FSpatialVector(FVector(1,0,0), FVector::ZeroVector);
}

FSpatialTransform UMBSSphericalJoint::GetJointTransform(float Position) const
{
	return FSpatialTransform(FQuat::Identity, FVector::ZeroVector);
}
