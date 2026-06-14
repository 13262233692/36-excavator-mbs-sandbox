#include "Vehicle/PowerShovelPlayerController.h"
#include "Vehicle/PowerShovelActor.h"
#include "Camera/CameraActor.h"
#include "GameFramework/SpringArmComponent.h"
#include "Kismet/GameplayStatics.h"

APowerShovelPlayerController::APowerShovelPlayerController()
{
	PrimaryActorTick.bCanEverTick = true;

	SwingSensitivity = 1.0f;
	HoistSensitivity = 1.0f;
	CrowdSensitivity = 1.0f;
	PropelSensitivity = 1.0f;
	InputSmoothing = 5.0f;

	CameraDistance = 1500.0f;
	CameraHeight = 800.0f;
	CameraPitch = -20.0f;
	CameraOrbitSpeed = 2.0f;
	bInvertY = false;

	RawSwingInput = 0.0f;
	RawHoistInput = 0.0f;
	RawCrowdInput = 0.0f;
	RawPropelLeft = 0.0f;
	RawPropelRight = 0.0f;

	SmoothedSwing = 0.0f;
	SmoothedHoist = 0.0f;
	SmoothedCrowd = 0.0f;
	SmoothedPropelLeft = 0.0f;
	SmoothedPropelRight = 0.0f;

	CameraYawAngle = 0.0f;
	CameraPitchAngle = -20.0f;
	TargetCameraDistance = 1500.0f;
	CurrentCameraDistance = 1500.0f;

	bIsDigging = false;
	ControlledShovel = nullptr;
}

void APowerShovelPlayerController::BeginPlay()
{
	Super::BeginPlay();

	TArray<AActor*> Shovels;
	UGameplayStatics::GetAllActorsOfClass(GetWorld(), APowerShovelActor::StaticClass(), Shovels);
	if (Shovels.Num() > 0)
	{
		SetControlledShovel(Cast<APowerShovelActor>(Shovels[0]));
	}

	if (PlayerCameraManager)
	{
		CurrentCameraDistance = CameraDistance;
		TargetCameraDistance = CameraDistance;
	}
}

void APowerShovelPlayerController::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	UpdateInputSmoothing(DeltaTime);
	UpdateCamera(DeltaTime);

	if (ControlledShovel)
	{
		ControlledShovel->SetSwingInput(SmoothedSwing);
		ControlledShovel->SetHoistInput(SmoothedHoist);
		ControlledShovel->SetCrowdInput(SmoothedCrowd);
		ControlledShovel->SetPropelInput(SmoothedPropelLeft, SmoothedPropelRight);
	}
}

void APowerShovelPlayerController::SetupInputComponent()
{
	Super::SetupInputComponent();

	InputComponent->BindAxis(TEXT("Swing"), this, &APowerShovelPlayerController::Input_Swing);
	InputComponent->BindAxis(TEXT("Hoist"), this, &APowerShovelPlayerController::Input_Hoist);
	InputComponent->BindAxis(TEXT("Crowd"), this, &APowerShovelPlayerController::Input_Crowd);
	InputComponent->BindAxis(TEXT("PropelLeft"), this, &APowerShovelPlayerController::Input_PropelLeft);
	InputComponent->BindAxis(TEXT("PropelRight"), this, &APowerShovelPlayerController::Input_PropelRight);
	InputComponent->BindAxis(TEXT("CameraYaw"), this, &APowerShovelPlayerController::Input_CameraYaw);
	InputComponent->BindAxis(TEXT("CameraPitch"), this, &APowerShovelPlayerController::Input_CameraPitch);
	InputComponent->BindAxis(TEXT("CameraZoom"), this, &APowerShovelPlayerController::Input_CameraZoom);

	InputComponent->BindAction(TEXT("Dump"), IE_Pressed, this, &APowerShovelPlayerController::Input_Dump);
	InputComponent->BindAction(TEXT("Dig"), IE_Pressed, this, &APowerShovelPlayerController::Input_Dig);
}

void APowerShovelPlayerController::SetControlledShovel(APowerShovelActor* Shovel)
{
	ControlledShovel = Shovel;
}

void APowerShovelPlayerController::Input_Swing(float Value)
{
	RawSwingInput = FMath::Clamp(Value * SwingSensitivity, -1.0f, 1.0f);
}

void APowerShovelPlayerController::Input_Hoist(float Value)
{
	RawHoistInput = FMath::Clamp(Value * HoistSensitivity, -1.0f, 1.0f);
}

void APowerShovelPlayerController::Input_Crowd(float Value)
{
	RawCrowdInput = FMath::Clamp(Value * CrowdSensitivity, -1.0f, 1.0f);
}

void APowerShovelPlayerController::Input_PropelLeft(float Value)
{
	RawPropelLeft = FMath::Clamp(Value * PropelSensitivity, -1.0f, 1.0f);
}

void APowerShovelPlayerController::Input_PropelRight(float Value)
{
	RawPropelRight = FMath::Clamp(Value * PropelSensitivity, -1.0f, 1.0f);
}

void APowerShovelPlayerController::Input_CameraYaw(float Value)
{
	CameraYawAngle += Value * CameraOrbitSpeed;
}

void APowerShovelPlayerController::Input_CameraPitch(float Value)
{
	float PitchDelta = Value * CameraOrbitSpeed * (bInvertY ? 1.0f : -1.0f);
	CameraPitchAngle = FMath::Clamp(CameraPitchAngle + PitchDelta, -80.0f, 10.0f);
}

void APowerShovelPlayerController::Input_CameraZoom(float Value)
{
	TargetCameraDistance = FMath::Clamp(TargetCameraDistance + Value * 100.0f, 500.0f, 5000.0f);
}

void APowerShovelPlayerController::Input_Dump()
{
}

void APowerShovelPlayerController::Input_Dig()
{
	bIsDigging = !bIsDigging;
}

void APowerShovelPlayerController::UpdateInputSmoothing(float DeltaTime)
{
	float SmoothFactor = FMath::Min(1.0f, InputSmoothing * DeltaTime);

	SmoothedSwing = FMath::Lerp(SmoothedSwing, RawSwingInput, SmoothFactor);
	SmoothedHoist = FMath::Lerp(SmoothedHoist, RawHoistInput, SmoothFactor);
	SmoothedCrowd = FMath::Lerp(SmoothedCrowd, RawCrowdInput, SmoothFactor);
	SmoothedPropelLeft = FMath::Lerp(SmoothedPropelLeft, RawPropelLeft, SmoothFactor);
	SmoothedPropelRight = FMath::Lerp(SmoothedPropelRight, RawPropelRight, SmoothFactor);
}

void APowerShovelPlayerController::UpdateCamera(float DeltaTime)
{
	if (!ControlledShovel) return;
	if (!PlayerCameraManager) return;

	CurrentCameraDistance = FMath::Lerp(CurrentCameraDistance, TargetCameraDistance, 5.0f * DeltaTime);

	FVector TargetLocation = ControlledShovel->GetActorLocation();
	TargetLocation.Z += CameraHeight;

	FRotator CameraRot(CameraPitchAngle, CameraYawAngle, 0.0f);
	FVector CameraOffset = CameraRot.Vector() * -CurrentCameraDistance;

	FVector CameraLocation = TargetLocation + CameraOffset;

	FRotator LookAtRot = (TargetLocation - CameraLocation).Rotation();

	PlayerCameraManager->SetActorLocationAndRotation(CameraLocation, LookAtRot);
}
