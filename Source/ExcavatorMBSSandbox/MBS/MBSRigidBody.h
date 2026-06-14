#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "MBSJointTypes.h"
#include "MBSRigidBody.generated.h"

class UMBSJoint;

USTRUCT(BlueprintType)
struct FMBSRigidBodyState
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector Position = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FQuat Rotation = FQuat::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector LinearVelocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector AngularVelocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector LinearAcceleration = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector AngularAcceleration = FVector::ZeroVector;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSRigidBody : public UObject
{
	GENERATED_BODY()

public:
	UMBSRigidBody();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Properties")
	FName BodyName;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Properties")
	float Mass = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Properties")
	FVector CenterOfMass = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Properties")
	FVector InertiaDiagonal = FVector(100.0f, 100.0f, 100.0f);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|State")
	FMBSRigidBodyState State;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|State")
	FMBSRigidBodyState PrevState;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Joints")
	TObjectPtr<UMBSJoint> ParentJoint;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Joints")
	TArray<TObjectPtr<UMBSJoint>> ChildJoints;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Forces")
	FVector ExternalForce = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Forces")
	FVector ExternalTorque = FVector::ZeroVector;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	FSpatialInertia GetSpatialInertia() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	FMatrix GetInertiaTensor() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	FSpatialVector GetSpatialVelocity() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	FSpatialVector GetSpatialAcceleration() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void SetSpatialVelocity(const FSpatialVector& Velocity);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void AddForceAtPoint(const FVector& Force, const FVector& Point);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void TransformFromLocalToWorld(const FVector& LocalPoint, FVector& OutWorldPoint) const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void TransformFromWorldToLocal(const FVector& WorldPoint, FVector& OutLocalPoint) const;

	int32 BodyIndex;
	FSpatialTransform X_0_i;
	FSpatialTransform X_p_i;
	FSpatialVector v_i;
	FSpatialVector a_i;
	FSpatialVector f_i;
	FSpatialInertia I_i;
	FArticulatedBodyInertia IA_i;
	FSpatialVector pA_i;

private:
};
