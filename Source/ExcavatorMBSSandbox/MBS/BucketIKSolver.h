#pragma once

#include "CoreMinimal.h"
#include "Math/DenavitHartenberg.h"
#include "MBS/MBSRigidBody.h"
#include "MBS/MBSJoint.h"
#include "BucketIKSolver.generated.h"

UENUM(BlueprintType)
enum class EPowerShovelJointIndex : uint8
{
	Swing		UMETA(DisplayName = "Swing (Revolute Z)"),
	BoomHinge	UMETA(DisplayName = "Boom Hinge (Revolute Y)"),
	Crowd		UMETA(DisplayName = "Crowd (Prismatic X)"),
	BucketPin	UMETA(DisplayName = "Bucket Pin (Revolute Y)"),
	MAX			UMETA(Hidden)
};

USTRUCT(BlueprintType)
struct FPowerShovelDHParams
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	FDHParam Swing;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	FDHParam BoomHinge;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	FDHParam Crowd;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	FDHParam BucketPin;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	FVector TCPOffset = FVector(150.0f, 0.0f, -100.0f);
};

USTRUCT(BlueprintType)
struct FPowerShovelJointState
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float SwingAngle = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float BoomAngle = 45.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float CrowdPosition = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float BucketAngle = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float SwingVelocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float BoomVelocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float CrowdVelocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joints")
	float BucketVelocity = 0.0f;

	TArray<float> GetPositions() const
	{
		TArray<float> Positions;
		Positions.Add(FMath::DegreesToRadians(SwingAngle));
		Positions.Add(FMath::DegreesToRadians(BoomAngle));
		Positions.Add(CrowdPosition);
		Positions.Add(FMath::DegreesToRadians(BucketAngle));
		return Positions;
	}

	TArray<float> GetVelocities() const
	{
		TArray<float> Vels;
		Vels.Add(FMath::DegreesToRadians(SwingVelocity));
		Vels.Add(FMath::DegreesToRadians(BoomVelocity));
		Vels.Add(CrowdVelocity);
		Vels.Add(FMath::DegreesToRadians(BucketVelocity));
		return Vels;
	}
};

USTRUCT(BlueprintType)
struct FBucketTCPState
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	FVector WorldPosition = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	FQuat WorldRotation = FQuat::Identity;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	FVector LinearVelocity = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	FVector AngularVelocity = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	float KineticEnergy = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	float Speed = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "TCP")
	FVector MomentumVector = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct FTrajectoryPrediction
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	TArray<FVector> PredictedPositions;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	float PredictionTimeHorizon = 0.5f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	int32 NumPredictionSteps = 24;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	bool bWillCollide = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	float TimeToCollision = -1.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	float MinimumDistance = FLT_MAX;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Prediction")
	FVector ClosestApproachPoint = FVector::ZeroVector;
};

UCLASS(BlueprintType, ClassGroup = (IK))
class EXCAVATORMBSSANDBOX_API UBucketIKSolver : public UObject
{
	GENERATED_BODY()

public:
	UBucketIKSolver();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Config")
	FPowerShovelDHParams DHParams;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Config")
	float BucketMass = 25000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Config")
	float PayloadMass = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Prediction")
	float PredictionTimeHorizon = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Prediction")
	int32 NumPredictionSteps = 24;

	UFUNCTION(BlueprintCallable, Category = "IK")
	void InitializeForPowerShovel(float BoomLength, float DipperStickLength, float SwingHeight, float BoomPivotHeight);

	UFUNCTION(BlueprintCallable, Category = "IK")
	FBucketTCPState ComputeTCPState(const FPowerShovelJointState& JointState, const FTransform& WorldBaseTransform);

	UFUNCTION(BlueprintCallable, Category = "IK")
	FTrajectoryPrediction PredictTrajectory(const FPowerShovelJointState& JointState, const FTransform& WorldBaseTransform, const TArray<struct FCollisionZone>& CollisionZones);

	UFUNCTION(BlueprintCallable, Category = "IK")
	FPowerShovelJointState ComputeInverseKinematics(const FVector& TargetWorldPosition, const FTransform& WorldBaseTransform, const FPowerShovelJointState& CurrentState);

	UFUNCTION(BlueprintCallable, Category = "IK")
	TArray<float> ComputeJointVelocitiesForTCPVelocity(const FPowerShovelJointState& CurrentState, const FSpatialVector& DesiredTCPVelocity);

	UFUNCTION(BlueprintCallable, Category = "IK")
	FMatrix ComputeCurrentJacobian(const FPowerShovelJointState& CurrentState);

	UFUNCTION(BlueprintCallable, Category = "IK")
	TArray<FDHParam> GetDHParamArray() const;

	UFUNCTION(BlueprintCallable, Category = "IK")
	bool IsInSingularity(const FPowerShovelJointState& CurrentState, float Threshold = 0.001f);

	UFUNCTION(BlueprintCallable, Category = "IK")
	float ComputeStoppingDistance(const FBucketTCPState& TCPState, float DecelerationLimit = 2000.0f);

	UFUNCTION(BlueprintCallable, Category = "IK")
	FSpatialTransform GetTCPTransformInBaseFrame(const FPowerShovelJointState& JointState);

private:
	TArray<FVector> PredictFuturePositions(const FVector& CurrentPos, const FVector& CurrentVel, const FVector& CurrentAccel, float TimeHorizon, int32 Steps);

	float ComputePointToZoneDistance(const FVector& Point, const struct FCollisionZone& Zone);
	bool CheckPointInZone(const FVector& Point, const struct FCollisionZone& Zone);
};
