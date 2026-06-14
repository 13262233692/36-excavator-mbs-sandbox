#pragma once

#include "CoreMinimal.h"
#include "MBS/CollisionZone.h"
#include "MBS/BucketIKSolver.h"
#include "AntiCollisionGateway.generated.h"

UENUM(BlueprintType)
enum class EGatewayOverrideMode : uint8
{
	None			UMETA(DisplayName = "No Override - Pass Through"),
	AdvisoryLimit	UMETA(DisplayName = "Advisory - Soft Limit"),
	WarningLimit	UMETA(DisplayName = "Warning - Medium Limit"),
	CriticalBrake	UMETA(DisplayName = "Critical - Hard Brake"),
	FullStop		UMETA(DisplayName = "Full Stop - All Motion Halted"),
	MAX				UMETA(Hidden)
};

USTRUCT(BlueprintType)
struct FGatewayControlCommand
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	EGatewayOverrideMode OverrideMode = EGatewayOverrideMode::None;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float SwingVelocityLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float CrowdVelocityLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float HoistVelocityLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float MaxReversalTorqueMultiplier = 1.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float SwingTorqueLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float CrowdTorqueLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float HoistTorqueLimit = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	bool bOverrideInputs = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	FVector DesiredTCPVelocity = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	float CommandAuthority = 1.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	FName TriggeringZone = NAME_None;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway")
	ECollisionWarningLevel WarningLevel = ECollisionWarningLevel::Normal;
};

USTRUCT(BlueprintType)
struct FGatewayDiagnostics
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	int32 GateCheckCount = 0;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	int32 OverrideCount = 0;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	int32 EmergencyStopCount = 0;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float LastCheckTime = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float AverageCheckTimeMs = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float MaxCheckTimeMs = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float MinDistanceToZone = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float PredictedTimeToCollision = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float TCPSpeed = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	float TCPKineticEnergy = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Diagnostics")
	bool bGatewayActive = false;
};

UCLASS(BlueprintType, ClassGroup = (Safety))
class EXCAVATORMBSSANDBOX_API UAntiCollisionGateway : public UObject
{
	GENERATED_BODY()

public:
	UAntiCollisionGateway();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	bool bGatewayEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float PredictionTimeHorizon = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float HardStopDeceleration = 3000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float AdvisorySpeedLimitFactor = 0.8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float WarningSpeedLimitFactor = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float CriticalSpeedLimitFactor = 0.2f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float EmergencyTorqueLimitFactor = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float MinimumSafeDistance = 300.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	float MaxTCPVelocity = 2000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway Config")
	TArray<FCollisionZone> CollisionZones;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway State")
	FGatewayControlCommand CurrentCommand;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Gateway State")
	FGatewayDiagnostics Diagnostics;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gateway State")
	UBucketIKSolver* IKSolver;

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	void InitializeGateway(float BoomLength, float DipperStickLength, float SwingHeight, float BoomPivotHeight);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	FGatewayControlCommand ProcessSafetyCheck(
		const FPowerShovelJointState& CurrentJointState,
		const FTransform& WorldBaseTransform,
		const FPowerShovelJointState& DesiredJointState,
		float DeltaTime
	);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	FPowerShovelJointState ApplyGatewayCommand(
		const FPowerShovelJointState& OriginalCommand,
		const FGatewayControlCommand& GatewayCommand,
		const FPowerShovelJointState& CurrentState
	);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	void AddCollisionZone(const FCollisionZone& Zone);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	void RemoveCollisionZone(FName ZoneName);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	void EnableCollisionZone(FName ZoneName, bool bEnable);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	void DrawDebugZones(UWorld* World, float Duration = 0.0f);

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	const FTrajectoryPrediction& GetLastTrajectoryPrediction() const { return LastPrediction; }

	UFUNCTION(BlueprintCallable, Category = "Gateway")
	const FBucketTCPState& GetLastTCPState() const { return LastTCPState; }

private:
	FGatewayControlCommand ComputeLimitsFromWarningLevel(ECollisionWarningLevel Level);

	ECollisionWarningLevel ComputeOverallWarningLevel(const FVector& TCPPos, const FVector& TCPVel);

	float ComputeSafeSpeedForDistance(float Distance, float Deceleration);

	FVector ComputeSafeTCPVelocity(const FVector& DesiredVelocity, const FVector& ClosestPoint, float Distance);

	FTrajectoryPrediction LastPrediction;
	FBucketTCPState LastTCPState;
	float TotalCheckTime;
};
