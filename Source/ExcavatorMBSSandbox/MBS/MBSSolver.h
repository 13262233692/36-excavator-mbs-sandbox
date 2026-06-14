#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "MBSRigidBody.h"
#include "MBSJoint.h"
#include "MBSSolver.generated.h"

UENUM(BlueprintType)
enum class EMBSIntegratorType : uint8
{
	EulerExplicit		UMETA(DisplayName = "Explicit Euler"),
	EulerSemiImplicit	UMETA(DisplayName = "Semi-Implicit Euler"),
	Verlet				UMETA(DisplayName = "Verlet"),
	RK4					UMETA(DisplayName = "RK4")
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSSolver : public UObject
{
	GENERATED_BODY()

public:
	UMBSSolver();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Solver")
	EMBSIntegratorType IntegratorType = EMBSIntegratorType::EulerSemiImplicit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Solver")
	float FixedTimestep = 1.0f / 240.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Solver")
	int32 MaxSubsteps = 10;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Gravity")
	FVector Gravity = FVector(0, 0, -981.0f);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Damping")
	float GlobalLinearDamping = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Damping")
	float GlobalAngularDamping = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> RootBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TArray<TObjectPtr<UMBSRigidBody>> Bodies;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TArray<TObjectPtr<UMBSJoint>> Joints;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void Initialize();

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void Step(float DeltaTime);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void StepFixed(float InTimestep);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	UMBSRigidBody* AddRigidBody(FName InName, UMBSRigidBody* Parent, const FTransform& RelativeTransform);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	UMBSJoint* AddJoint(FName InName, EMBSJointType InType, UMBSRigidBody* Parent, UMBSRigidBody* Child,
		const FVector& AnchorOnParent = FVector::ZeroVector,
		const FVector& AnchorOnChild = FVector::ZeroVector,
		EMBSJointAxis Axis = EMBSJointAxis::Z);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void SetJointTorqueByName(FName JointName, float Torque);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float GetJointPositionByName(FName JointName) const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	UMBSRigidBody* GetBodyByName(FName InName) const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	UMBSJoint* GetJointByName(FName InName) const;

	void ForwardDynamics();
	void InverseDynamics();

protected:
	void UpdateBodyIndices();
	void ComputeKinematics();
	void ComputeInverseDynamics();
	void ComputeArticulatedBodyInertia();
	void ComputeForwardDynamics();
	void Integrate(float dt);
	void IntegrateEulerExplicit(float dt);
	void IntegrateEulerSemiImplicit(float dt);

	void UpdateBodyTransformsFromState();

	FSpatialVector ComputeGravityWrench(const UMBSRigidBody* Body) const;

private:
	bool bIsInitialized = false;
	float AccumulatedTime = 0.0f;
};
