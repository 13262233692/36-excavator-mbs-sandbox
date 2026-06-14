#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "MBSConstraint.generated.h"

class UMBSRigidBody;

UENUM(BlueprintType)
enum class EMBSConstraintType : uint8
{
	LinearActuator	UMETA(DisplayName = "Linear Actuator (Hydraulic Cylinder)"),
	CablePulley		UMETA(DisplayName = "Cable Pulley System"),
	Distance		UMETA(DisplayName = "Distance Constraint")
};

USTRUCT(BlueprintType)
struct FMBSConstraintState
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float PositionError = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float VelocityError = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float AppliedForce = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float RawUnclampedForce = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float EffectiveStiffness = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float EffectiveDamping = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	bool bWasClamped = false;
};

UCLASS(BlueprintType, Abstract, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSConstraint : public UObject
{
	GENERATED_BODY()

public:
	UMBSConstraint();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Constraint")
	FName ConstraintName;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Constraint")
	EMBSConstraintType ConstraintType = EMBSConstraintType::Distance;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Constraint")
	float Stiffness = 1000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Constraint")
	float Damping = 10000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|State")
	FMBSConstraintState ConstraintState;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation")
	bool bIsActuated = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation", meta = (EditCondition = "bIsActuated"))
	float MaxForce = 500000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation", meta = (EditCondition = "bIsActuated"))
	float DesiredLength = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Actuation", meta = (EditCondition = "bIsActuated"))
	float DesiredVelocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float ForceRampingTime = 0.03f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float AbsoluteMaxForce = 5000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float SoftnessVelocityThreshold = 200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float MinStiffnessRatio = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float EmergencyStiffnessMultiplier = 0.2f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float EmergencyDampingMultiplier = 5.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	bool bIsInEmergencyMode = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> BodyA;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "MBS|Hierarchy")
	TObjectPtr<UMBSRigidBody> BodyB;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Anchors")
	FVector AnchorOnA = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Anchors")
	FVector AnchorOnB = FVector::ZeroVector;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float GetCurrentLength() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float GetCurrentVelocity() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual void ComputeForces();

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual void ApplyForces();

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float ComputeLength() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	virtual float ComputeVelocity() const;

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	void SetEmergencyMode(bool bEmergency);

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	void ResetRamping();

	UFUNCTION(BlueprintCallable, Category = "MBS|Stability")
	virtual void UpdateStabilityParams(float DeltaTime);

	int32 ConstraintIndex;

protected:
	float RampForce(float TargetForce, float DeltaTime);
	float ComputeAdaptiveStiffness(float VelocityErrorMagnitude) const;
	float ComputeAdaptiveDamping(float VelocityErrorMagnitude) const;
	float SanitizeForceValue(float Force) const;

private:
	float PreviousAppliedForce = 0.0f;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSHydraulicCylinder : public UMBSConstraint
{
	GENERATED_BODY()

public:
	UMBSHydraulicCylinder();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float MinLength = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float MaxLength = 300.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float PistonArea = 0.01f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float MaxPressure = 35000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float CurrentPressure = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Hydraulic")
	float RodDiameterRatio = 0.5f;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void SetFlowRate(float FlowRate);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float GetPistonSideForce() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float GetRodSideForce() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float GetExtensionRatio() const;

	virtual void ComputeForces() override;

private:
	float TargetLength = 0.0f;
};

USTRUCT(BlueprintType)
struct FMBSPulley
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FName PulleyName;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	FVector AnchorPoint = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float Radius = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	TObjectPtr<UMBSRigidBody> AttachedBody;
};

UCLASS(BlueprintType, ClassGroup = (MBS))
class EXCAVATORMBSSANDBOX_API UMBSCablePulleySystem : public UMBSConstraint
{
	GENERATED_BODY()

public:
	UMBSCablePulleySystem();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	TArray<FMBSPulley> Pulleys;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	float CableTotalLength = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	float CableStiffness = 10000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	float CableDamping = 50000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	float CableDiameter = 10.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	float CableDensity = 7850.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Cable")
	int32 MechanicalAdvantage = 1;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumRadius = 200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumAngularPosition = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumAngularVelocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumTorque = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumInertia = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Drum")
	float DrumCoulombFriction = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float MaxCableTension = 2000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float CableSoftnessVelocityThreshold = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS|Stability")
	float CableMinStiffnessRatio = 0.05f;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float ComputeCableLength() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float ComputeCableVelocity() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void SetDrumTorque(float InTorque);

	UFUNCTION(BlueprintCallable, Category = "MBS")
	float GetCableTension() const;

	UFUNCTION(BlueprintCallable, Category = "MBS")
	void UpdateDrumDynamics(float DeltaTime);

	virtual void ComputeForces() override;
	virtual void ApplyForces() override;

private:
	float CableTension = 0.0f;
	FVector GetPulleyWorldPosition(const FMBSPulley& Pulley) const;
};
