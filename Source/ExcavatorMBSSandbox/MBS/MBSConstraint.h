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

	int32 ConstraintIndex;

protected:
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
