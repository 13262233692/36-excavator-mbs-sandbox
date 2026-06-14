#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "DenavitHartenberg.generated.h"

USTRUCT(BlueprintType)
struct FDHParam
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	float Theta = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	float D = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	float A = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	float Alpha = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	bool bIsRevolute = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "D-H")
	float JointOffset = 0.0f;
};

UCLASS(BlueprintType, ClassGroup = (IK))
class EXCAVATORMBSSANDBOX_API UDenavitHartenberg : public UObject
{
	GENERATED_BODY()

public:
	UDenavitHartenberg();

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix ComputeDHTransform(float Theta, float D, float A, float Alpha);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix ComputeDHTransformFromParam(const FDHParam& Param, float JointValue);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix ComputeForwardKinematics(const TArray<FDHParam>& Params, const TArray<float>& JointValues);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FSpatialTransform ComputeForwardKinematicsSpatial(const TArray<FDHParam>& Params, const TArray<float>& JointValues);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix ComputeHomogeneousTransform(const FVector& Position, const FQuat& Rotation);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static TArray<FMatrix> ComputeAllLinkTransforms(const TArray<FDHParam>& Params, const TArray<float>& JointValues);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix ComputeJacobian(const TArray<FDHParam>& Params, const TArray<float>& JointValues);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FSpatialVector ComputeTwistFromJointVelocities(const TArray<FDHParam>& Params, const TArray<float>& JointValues, const TArray<float>& JointVelocities);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static TArray<float> ComputeJointVelocitiesFromTwist(const TArray<FDHParam>& Params, const TArray<float>& JointValues, const FSpatialVector& DesiredTwist);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FVector ExtractPosition(const FMatrix& Transform);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FQuat ExtractRotation(const FMatrix& Transform);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static float WrapAngle(float Angle);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FVector ComputeTCPVelocity(const FMatrix& Jacobian, const TArray<float>& JointVelocities);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static bool CheckSingularity(const FMatrix& Jacobian, float Threshold = 0.001f);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FMatrix InverseHomogeneous(const FMatrix& Transform);

	UFUNCTION(BlueprintCallable, Category = "D-H")
	static FSpatialTransform ExtractSpatialTransform(const FMatrix& Homogeneous);

private:
	static FVector GetZAxis(const FMatrix& Transform);
	static FVector GetOrigin(const FMatrix& Transform);
};
