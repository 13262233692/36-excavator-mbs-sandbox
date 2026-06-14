#include "ExcavatorMBSGameMode.h"
#include "Vehicle/PowerShovelPlayerController.h"

AExcavatorMBSGameMode::AExcavatorMBSGameMode()
{
	PrimaryActorTick.bCanEverTick = true;

	PlayerControllerClass = APowerShovelPlayerController::StaticClass();
	FixedPhysicsTimestep = 1.0f / 240.0f;
	MaxPhysicsSubsteps = 10;
}

void AExcavatorMBSGameMode::BeginPlay()
{
	Super::BeginPlay();
}

void AExcavatorMBSGameMode::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
}
