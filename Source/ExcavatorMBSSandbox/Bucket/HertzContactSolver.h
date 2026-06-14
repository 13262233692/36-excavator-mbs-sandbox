#pragma once

#include "CoreMinimal.h"
#include "HertzContactSolver.generated.h"

USTRUCT(BlueprintType)
struct FHertzContactParams
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float YoungsModulus1 = 2.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float YoungsModulus2 = 1.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float PoissonRatio1 = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float PoissonRatio2 = 0.25f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float Radius1 = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hertz")
	float Radius2 = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
	float StaticFrictionCoeff = 0.8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
	float DynamicFrictionCoeff = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Damping")
	float RestitutionCoefficient = 0.2f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Damping")
	float ViscousDamping = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float MaxPenetrationRatio = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float MaxNormalForce = 500000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float PenetrationSoftnessThreshold = 0.02f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float HighVelocityDampingBoost = 5.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float VelocitySoftnessThreshold = 500.0f;
};

USTRUCT(BlueprintType)
struct FHertzContactResult
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	bool bIsInContact = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	float PenetrationDepth = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	float ContactRadius = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	float MaxContactPressure = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	float NormalForceMagnitude = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	float ShearForceMagnitude = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	FVector NormalForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	FVector ShearForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	FVector TotalForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	FVector ContactPoint = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz")
	FVector ContactNormal = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz|Stability")
	float EffectivePenetration = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz|Stability")
	bool bWasForceClamped = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Hertz|Stability")
	float DampingMultiplier = 1.0f;
};

UCLASS(BlueprintType, ClassGroup = (Physics))
class EXCAVATORMBSSANDBOX_API UHertzContactSolver : public UObject
{
	GENERATED_BODY()

public:
	UHertzContactSolver();

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static FHertzContactResult SolveSpherePlaneContact(
		float Penetration,
		float SphereRadius,
		const FVector& Normal,
		const FVector& RelativeVelocity,
		const FHertzContactParams& Params,
		float DeltaTime
	);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static FHertzContactResult SolveSphereSphereContact(
		float Penetration,
		float Radius1,
		float Radius2,
		const FVector& Normal,
		const FVector& RelativeVelocity,
		const FHertzContactParams& Params,
		float DeltaTime
	);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeCombinedModulus(float E1, float E2, float Nu1, float Nu2);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeCombinedRadius(float R1, float R2);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeNormalForce(float Penetration, float CombinedModulus, float CombinedRadius);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeContactRadius(float Penetration, float CombinedRadius);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeMaxPressure(float NormalForce, float ContactRadius);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static FVector ComputeMindlinShearForce(
		const FVector& TangentialDisplacement,
		float NormalForce,
		float CombinedModulus,
		float CombinedRadius,
		float FrictionCoeff
	);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static float ComputeHuntCrossleyDamping(
		float Penetration,
		float PenetrationVelocity,
		float Restitution,
		float NormalForce
	);

	UFUNCTION(BlueprintCallable, Category = "Hertz")
	static FVector ComputeFrictionForce(
		const FVector& TangentialVelocity,
		float NormalForce,
		float StaticFriction,
		float DynamicFriction,
		float ViscousDamping,
		float& TangentialDeflection,
		float DeltaTime
	);

private:
	static float SmoothStep(float Edge0, float Edge1, float X);
};
