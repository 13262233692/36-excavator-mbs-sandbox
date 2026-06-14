#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "OreActor.generated.h"

class UStaticMeshComponent;

UENUM(BlueprintType)
enum class EOreType : uint8
{
	Boulder		UMETA(DisplayName = "Boulder"),
	Gravel		UMETA(DisplayName = "Gravel"),
	Coal		UMETA(DisplayName = "Coal"),
	IronOre		UMETA(DisplayName = "Iron Ore"),
	CopperOre	UMETA(DisplayName = "Copper Ore"),
	GoldOre		UMETA(DisplayName = "Gold Ore")
};

USTRUCT(BlueprintType)
struct FOreContactInfo
{
	GENERATED_BODY()

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore")
	FVector ContactPosition = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore")
	FVector ContactForce = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore")
	float ContactDepth = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore")
	float ContactAge = 0.0f;
};

UCLASS(Blueprintable, ClassGroup = (Ore))
class EXCAVATORMBSSANDBOX_API AOreActor : public AActor
{
	GENERATED_BODY()

public:
	AOreActor();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|Components")
	UStaticMeshComponent* OreMesh;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Properties")
	EOreType OreType = EOreType::Boulder;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Properties")
	float OreRadius = 100.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Properties")
	float OreMass = 5000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Properties")
	float Density = 3000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Material")
	float YoungsModulus = 1.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Material")
	float PoissonRatio = 0.25f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Material")
	float Restitution = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Material")
	float StaticFriction = 0.8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Material")
	float DynamicFriction = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|State")
	FVector LinearVelocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|State")
	FVector AngularVelocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|State")
	FVector LinearAcceleration = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|State")
	FVector AngularAcceleration = FVector::ZeroVector;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|State")
	bool bIsGrounded = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|State")
	bool bIsInBucket = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|State")
	bool bIsAttached = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Attraction")
	float AttractionStrength = 5000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Attraction")
	float AttachmentThreshold = 10.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Forces")
	FVector TotalForce = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Forces")
	FVector TotalTorque = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Physics")
	float LinearDamping = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Physics")
	float AngularDamping = 0.2f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Physics")
	FVector Gravity = FVector(0, 0, -981.0f);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Contacts")
	TArray<FOreContactInfo> Contacts;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Debug")
	bool bDrawDebug = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float MaxLinearVelocity = 3000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float MaxAngularVelocity = 10.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float MaxForcePerStep = 5000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float MaxTorquePerStep = 500000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float MaxPositionOffsetPerStep = 200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float EnergyExplosionThreshold = 1.0e8f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float WorldZMin = -1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float WorldZMax = 20000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ore|Stability")
	float WorldXYMax = 100000.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|Stability")
	int32 StabilityViolationCount = 0;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Ore|Stability")
	bool bIsInStableState = true;

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void InitializeOre();

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void AddContactForce(const FVector& Force, const FVector& Position);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void ApplyForce(const FVector& Force);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void ApplyTorque(const FVector& Torque);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void UpdatePhysics(float DeltaTime);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void AttachToBucket(USceneComponent* BucketComponent);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void DetachFromBucket();

	UFUNCTION(BlueprintCallable, Category = "Ore")
	float GetOreRadius() const { return OreRadius; }

	UFUNCTION(BlueprintCallable, Category = "Ore")
	float GetOreMass() const { return OreMass; }

	UFUNCTION(BlueprintCallable, Category = "Ore")
	FVector GetVelocity() const { return LinearVelocity; }

	UFUNCTION(BlueprintCallable, Category = "Ore")
	FVector GetInertiaTensorDiagonal() const;

	UFUNCTION(BlueprintCallable, Category = "Ore")
	float GetKineticEnergy() const;

	UFUNCTION(BlueprintCallable, Category = "Ore")
	float GetPotentialEnergy(float GroundHeight = 0.0f) const;

	UFUNCTION(BlueprintCallable, Category = "Ore")
	bool CheckGroundCollision(float GroundHeight);

	UFUNCTION(BlueprintCallable, Category = "Ore")
	void ResolveGroundCollision(float GroundHeight);

	virtual void Tick(float DeltaTime) override;
	virtual void BeginPlay() override;

protected:
	void UpdateContacts(float DeltaTime);
	void ComputeInertiaTensor();
	void IntegrateSemiImplicitEuler(float DeltaTime);

	void EnforceVelocityLimits();
	void EnforceForceTorqueLimits();
	void EnforceWorldBounds();
	bool CheckEnergyExplosion();
	void RollbackToStableState();
	void SaveStableState();
	void SanitizeState();

private:
	FVector InertiaTensorDiagonal;
	TWeakObjectPtr<USceneComponent> AttachedBucket;
	FVector RelativeAttachPosition;
	FQuat RelativeAttachRotation;

	FVector SavedPosition;
	FQuat SavedRotation;
	FVector SavedLinearVelocity;
	FVector SavedAngularVelocity;
	float StableStateTimer = 0.0f;
};
