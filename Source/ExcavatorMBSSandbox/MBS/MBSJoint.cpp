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
	InTorque = FMath::Clamp(InTorque, -MaxTorque, MaxTorque);
	JointState.Torque = InTorque;
	tau = InTorque;
}

float UMBSJoint::ComputeFrictionTorque(float Velocity) const
{
	float FrictionTorque = 0.0f;

	if (FMath::Abs(Velocity) > KINDA_SMALL_NUMBER)
	{
		float Sign = FMath::Sign(Velocity);
		FrictionTorque = Sign * CoulombFrictionTorque + ViscousFrictionCoeff * Velocity;
	}
	else
	{
		float StaticFriction = CoulombFrictionTorque * 1.1f;
		FrictionTorque = FMath::Clamp(tau, -StaticFriction, StaticFriction);
	}

	return FrictionTorque;
}

void UMBSJoint::ApplyJointLimits()
{
	if (!bEnableLimits) return;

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
