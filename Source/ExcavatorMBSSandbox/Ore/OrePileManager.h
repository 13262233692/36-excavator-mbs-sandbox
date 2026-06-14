#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "OrePileManager.generated.h"

class AOreActor;

UENUM(BlueprintType)
enum class EOrePileShape : uint8
{
	Cone		UMETA(DisplayName = "Cone"),
	Flat		UMETA(DisplayName = "Flat Pile"),
	Random		UMETA(DisplayName = "Random")
};

UCLASS(Blueprintable, ClassGroup = (Ore))
class EXCAVATORMBSSANDBOX_API AOrePileManager : public AActor
{
	GENERATED_BODY()

public:
	AOrePileManager();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Generation")
	int32 NumOres = 100;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Generation")
	float PileRadius = 2000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Generation")
	float PileHeight = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Generation")
	EOrePileShape PileShape = EOrePileShape::Cone;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Size")
	float MinOreRadius = 30.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Size")
	float MaxOreRadius = 150.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Size")
	float SizeDistribution = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Material")
	EOreType DefaultOreType = EOreType::Boulder;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Material")
	float Density = 3000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Physics")
	bool bSimulatePhysics = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pile|Physics")
	float GroundHeight = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Pile|Ores")
	TArray<TObjectPtr<AOreActor>> OreActors;

	UPROPERTY(EditDefaultsOnly, Category = "Pile|Classes")
	TSubclassOf<AOreActor> OreClass;

	UFUNCTION(BlueprintCallable, Category = "Pile")
	void GenerateOrePile();

	UFUNCTION(BlueprintCallable, Category = "Pile")
	void ClearOrePile();

	UFUNCTION(BlueprintCallable, Category = "Pile")
	void ResetPile();

	UFUNCTION(BlueprintCallable, Category = "Pile")
	AOreActor* SpawnOre(const FVector& Location, float Radius);

	UFUNCTION(BlueprintCallable, Category = "Pile")
	float GetTotalPileMass() const;

	UFUNCTION(BlueprintCallable, Category = "Pile")
	int32 GetNumOres() const { return OreActors.Num(); }

	UFUNCTION(BlueprintCallable, Category = "Pile")
	TArray<AOreActor*> GetOresInRadius(const FVector& Center, float Radius) const;

	UFUNCTION(BlueprintCallable, Category = "Pile")
	TArray<AOreActor*> GetOresInVolume(const FVector& Min, const FVector& Max) const;

	virtual void BeginPlay() override;

protected:
	FVector GeneratePilePosition(int32 Index) const;
	float GenerateOreSize(int32 Index) const;

private:
};
