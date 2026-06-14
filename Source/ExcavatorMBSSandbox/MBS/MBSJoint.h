#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "MBSJointTypes.h"
#include "MBSJoint.generated.h"

class UMBSRigidBody;

UCLASS(BlueprintType, Abstract, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSJoint : public UObject
{
	GENERATED_BODY()

public:
	UMBSJoint();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	FName JointName;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	EMBSJointType JointType = EMBSJointType::Fixed;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	EMBSJointAxis JointAxis = EMBSJointAxis::Z;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	FVector AnchorOnParent = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	FVector AnchorOnChild = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Joint")
	FRotator RotationOffset = FRotator::ZeroRotator;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|State")
	FMBSJointState JointState;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Limits")
	bool bEnableLimits = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Limits", meta = (EditCondition = "bEnableLimits"))
	float LowerLimit = -180.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Limits", meta = (EditCondition = "bEnableLimits"))
	float UpperLimit = 180.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Friction")
	float CoulombFrictionTorque = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Friction")
	float ViscousFrictionCoeff = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation")
	float MaxTorque = 100000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation")
	float MaxVelocity = 2.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> ParentBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> ChildBody;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual int32 GetNumDegreesOfFreedom() const { return 0; }

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual FSpatialVector GetMotionSubspace() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual FSpatialTransform GetJointTransform(float Position) const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual FSpatialTransform GetTransformFromParent() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual void SetJointPosition(float InPosition);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float GetJointPosition() const { return JointState.Position; }

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual void SetJointVelocity(float InVelocity);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float GetJointVelocity() const { return JointState.Velocity; }

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual void SetJointTorque(float InTorque);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float GetJointTorque() const { return JointState.Torque; }

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float ComputeFrictionTorque(float Velocity) const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void ApplyJointLimits();

	FVector GetJointAxisVector() const;

	int32 JointIndex;
	float q;
	float qd;
	float qdd;
	float tau;
	FSpatialTransform X_p_i;
	FSpatialVector S;
	FSpatialVector c_J;
	float U;
	float D;
	float u;
	float d_inv;

protected:
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSRevoluteJoint : public UMBSJoint
{
	GENERATED_BODY()

public:
	UMBSRevoluteJoint();

	virtual int32 GetNumDegreesOfFreedom() const override { return 1; }
	virtual FSpatialVector GetMotionSubspace() const override;
	virtual FSpatialTransform GetJointTransform(float Position) const override;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSPrismaticJoint : public UMBSJoint
{
	GENERATED_BODY()

public:
	UMBSPrismaticJoint();

	virtual int32 GetNumDegreesOfFreedom() const override { return 1; }
	virtual FSpatialVector GetMotionSubspace() const override;
	virtual FSpatialTransform GetJointTransform(float Position) const override;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSFixedJoint : public UMBSJoint
{
	GENERATED_BODY()

public:
	UMBSFixedJoint();

	virtual int32 GetNumDegreesOfFreedom() const override { return 0; }
	virtual FSpatialVector GetMotionSubspace() const override;
	virtual FSpatialTransform GetJointTransform(float Position) const override;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSSphericalJoint : public UMBSJoint
{
	GENERATED_BODY()

public:
	UMBSSphericalJoint();

	virtual int32 GetNumDegreesOfFreedom() const override { return 3; }
	virtual FSpatialVector GetMotionSubspace() const override;
	virtual FSpatialTransform GetJointTransform(float Position) const override;
};
