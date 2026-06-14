#pragma once

#include "CoreMinimal.h"
#include "CollisionZone.generated.h"

UENUM(BlueprintType)
enum class ECollisionZoneType : uint8
{
	Box			UMETA(DisplayName = "Box Zone"),
	Sphere		UMETA(DisplayName = "Sphere Zone"),
	Cylinder	UMETA(DisplayName = "Cylinder Zone"),
	Mesh		UMETA(DisplayName = "Mesh Zone"),
	MAX			UMETA(Hidden)
};

UENUM(BlueprintType)
enum class ECollisionWarningLevel : uint8
{
	Normal		UMETA(DisplayName = "Normal - No Warning"),
	Advisory	UMETA(DisplayName = "Advisory - Proceed With Caution"),
	Warning		UMETA(DisplayName = "Warning - Reduce Speed"),
	Critical	UMETA(DisplayName = "Critical - Immediate Braking"),
	Imminent	UMETA(DisplayName = "Imminent Collision - Halt"),
	MAX			UMETA(Hidden)
};

USTRUCT(BlueprintType)
struct FCollisionZone
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FName ZoneName = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	ECollisionZoneType ZoneType = ECollisionZoneType::Box;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	bool bIsEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FVector WorldPosition = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FRotator WorldRotation = FRotator::ZeroRotator;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FVector BoxExtent = FVector(500.0f, 500.0f, 500.0f);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	float SphereRadius = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	float CylinderRadius = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	float CylinderHeight = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	float WarningRadius = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	float CriticalRadius = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FColor DebugColor = FColor::Red;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision Zone")
	FName AssociatedActorTag = NAME_None;

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	bool IsPointInsideZone(const FVector& WorldPoint) const;

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	float DistanceToZone(const FVector& WorldPoint) const;

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	ECollisionWarningLevel GetWarningLevel(const FVector& WorldPoint, const FVector& Velocity) const;

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	FVector GetClosestPointOnZone(const FVector& WorldPoint) const;

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	void DrawDebugZone(UWorld* World, float Duration = 0.0f) const;

private:
	FTransform GetWorldTransform() const;
	float DistanceToBox(const FVector& LocalPoint) const;
	float DistanceToSphere(const FVector& LocalPoint) const;
	float DistanceToCylinder(const FVector& LocalPoint) const;
	bool IsPointInsideBox(const FVector& LocalPoint) const;
	bool IsPointInsideSphere(const FVector& LocalPoint) const;
	bool IsPointInsideCylinder(const FVector& LocalPoint) const;
};

UCLASS(BlueprintType, ClassGroup = (Collision))
class EXCAVATORMBSSANDBOX_API UCollisionZoneLibrary : public UObject
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	static FCollisionZone CreateBoxZone(FName Name, FVector Position, FVector Extent, float WarningRadius = 1000.0f);

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	static FCollisionZone CreateSphereZone(FName Name, FVector Position, float Radius, float WarningRadius = 1000.0f);

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	static FCollisionZone CreateCylinderZone(FName Name, FVector Position, float Radius, float Height, float WarningRadius = 1000.0f);

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	static ECollisionWarningLevel GetHighestWarningLevel(const TArray<FCollisionZone>& Zones, const FVector& Point, const FVector& Velocity);

	UFUNCTION(BlueprintCallable, Category = "Collision Zone")
	static float GetMinimumDistanceToAnyZone(const TArray<FCollisionZone>& Zones, const FVector& Point);
};
