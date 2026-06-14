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

UENUM(BlueprintType)
enum class EMBSSolverState : uint8
{
	Stable			UMETA(DisplayName = "Stable"),
	Warning			UMETA(DisplayName = "Warning"),
	Emergency		UMETA(DisplayName = "Emergency Fuse"),
	Recovery		UMETA(DisplayName = "Recovery")
};

USTRUCT(BlueprintType)
struct FMBSSolverStats
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float TotalKineticEnergy = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float TotalPotentialEnergy = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float PeakJointTorque = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float PeakLinearVelocity = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float PeakAngularVelocity = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	float EnergyGrowthRatio = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	int32 EmergencyTriggerCount = 0;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	EMBSSolverState SolverState = EMBSSolverState::Stable;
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
	float FixedTimestep = 1.0f / 480.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Solver")
	int32 MaxSubsteps = 32;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Gravity")
	FVector Gravity = FVector(0, 0, -981.0f);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Damping")
	float GlobalLinearDamping = 0.05f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Damping")
	float GlobalAngularDamping = 0.05f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxLinearVelocityPerStep = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxAngularVelocityPerStep = 5.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxLinearAcceleration = 50000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxAngularAcceleration = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxPositionDeltaPerSubstep = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxRotationDeltaPerSubstep = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxJointTorque = 1.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float MaxConstraintForce = 5.0e6f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float WorldBoundsMinZ = -5000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float WorldBoundsMaxZ = 20000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Hard Limits")
	float WorldBoundsHorizontal = 100000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	float EnergyExplosionThreshold = 2.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	float EnergyWarningThreshold = 1.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	float EmergencyDampingFactor = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	int32 RecoverySteps = 60;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	bool bEnableEmergencyFuse = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Energy")
	bool bAutoRollbackOnExplosion = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Torque Ramping")
	float TorqueRampingTime = 0.05f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability|Torque Ramping")
	bool bEnableTorqueRamping = true;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> RootBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TArray<TObjectPtr<UMBSRigidBody>> Bodies;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TArray<TObjectPtr<UMBSJoint>> Joints;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Stats")
	FMBSSolverStats SolverStats;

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

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	void TriggerEmergencyFuse();

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	void RollbackToPrevState();

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	float ComputeTotalEnergy() const;

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	void ApplyEmergencyDamping(float DampingFactor);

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

	void ClampBodyVelocities();
	void ClampBodyAccelerations();
	void ClampJointTorques();
	void EnforceWorldBounds();
	void CheckForNaN();

	float MeasureEnergy() const;
	void UpdateStabilityMonitor(float PrevEnergy, float NewEnergy);
	void RampTorques(float dt);

private:
	bool bIsInitialized = false;
	float AccumulatedTime = 0.0f;

	float PreviousTotalEnergy = 0.0f;
	int32 RecoveryCounter = 0;
	EMBSSolverState InternalState = EMBSSolverState::Stable;

	TArray<float> PrevJointTorques;
	TArray<float> TargetJointTorques;

	FMBSRigidBodyState RollbackRootState;
};
