#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "ExcavatorMBSGameMode.generated.h"

UCLASS()
class EXCAVATORMBSSANDBOX_API AExcavatorMBSGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AExcavatorMBSGameMode();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Game")
	float FixedPhysicsTimestep = 1.0f / 240.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Game")
	int32 MaxPhysicsSubsteps = 10;

	virtual void BeginPlay() override;
	virtual void Tick(float DeltaTime) override;
};
