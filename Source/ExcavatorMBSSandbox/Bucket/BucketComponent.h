#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "HertzContactSolver.h"
#include "BucketComponent.generated.h"

class AOreActor;

USTRUCT(BlueprintType)
struct FBucketContactPoint
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket")
	FVector LocalPosition = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket")
	FVector LocalNormal = FVector(0, 0, 1);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket")
	float ContactRadius = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket")
	float HertzModulus = 2.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket")
	float PoissonRatio = 0.3f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	bool bIsInContact = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	float PenetrationDepth = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	FVector ContactForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	FVector NormalForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	FVector ShearForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket")
	TWeakObjectPtr<AOreActor> ContactedOre;
};

UCLASS(Blueprintable, ClassGroup = (Bucket), meta = (BlueprintSpawnableComponent))
class EXCAVATORMBSSANDBOX_API UBucketComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UBucketComponent();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Geometry")
	float BucketWidth = 350.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Geometry")
	float BucketDepth = 400.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Geometry")
	float BucketHeight = 250.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Geometry")
	float CuttingEdgeAngle = 45.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Contact Points")
	int32 NumContactPointsX = 5;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Contact Points")
	int32 NumContactPointsY = 3;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Contact Points")
	int32 NumContactPointsZ = 4;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Contact Points")
	float ContactPointRadius = 30.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Material")
	float YoungsModulus = 2.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Material")
	float PoissonRatio = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Material")
	float RestitutionCoefficient = 0.2f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Friction")
	float StaticFrictionCoeff = 0.8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Friction")
	float DynamicFrictionCoeff = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Adhesion")
	float CohesionStrength = 5000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Adhesion")
	float AdhesionForcePerArea = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Viscosity")
	float ViscousDamping = 500.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Contact Points")
	TArray<FBucketContactPoint> BottomContactPoints;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Contact Points")
	TArray<FBucketContactPoint> BackContactPoints;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Contact Points")
	TArray<FBucketContactPoint> LeftContactPoints;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Contact Points")
	TArray<FBucketContactPoint> RightContactPoints;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Payload")
	TArray<TWeakObjectPtr<AOreActor>> CapturedOres;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Payload")
	float TotalPayloadMass = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bucket|Payload")
	FVector PayloadCenterOfMass = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Debug")
	bool bDrawContactPoints = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Debug")
	bool bDrawContactForces = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Bucket|Debug")
	float DebugForceScale = 0.001f;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	void InitializeContactPoints();

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	void UpdateContacts(const TArray<AOreActor*>& Ores, float DeltaTime);

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	float ComputeTotalPayloadMass() const;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	FVector GetTotalContactForce() const;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	FVector GetTotalContactTorque() const;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	int32 GetNumActiveContacts() const;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	void AddPayload(AOreActor* Ore);

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	void RemovePayload(AOreActor* Ore);

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	bool IsOreInsideBucket(AOreActor* Ore) const;

	UFUNCTION(BlueprintCallable, Category = "Bucket")
	FTransform GetBulkMaterialTransform() const;

protected:
	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	void GenerateBottomContactPoints();
	void GenerateBackContactPoints();
	void GenerateSideContactPoints();

	void UpdateContactPoint(FBucketContactPoint& Point, const TArray<AOreActor*>& Ores, float DeltaTime);
	bool CheckOreContact(const FBucketContactPoint& Point, AOreActor* Ore, float& OutPenetration, FVector& OutNormal) const;

	FVector ComputeHertzNormalForce(float Penetration, float Radius, float CombinedModulus) const;
	FVector ComputeHertzShearForce(const FVector& TangentialVelocity, float NormalForceMagnitude, float DeltaTime) const;

	void UpdatePayloadMass();
	void UpdatePayloadCOM();
};
