#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"
#include "PowerShovelPlayerController.generated.h"

class APowerShovelActor;

UCLASS()
class EXCAVATORMBSSANDBOX_API APowerShovelPlayerController : public APlayerController
{
	GENERATED_BODY()

public:
	APowerShovelPlayerController();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Input")
	float SwingSensitivity = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Input")
	float HoistSensitivity = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Input")
	float CrowdSensitivity = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Input")
	float PropelSensitivity = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Input")
	float InputSmoothing = 5.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Target")
	APowerShovelActor* ControlledShovel;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float CameraDistance = 1500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float CameraHeight = 800.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float CameraPitch = -20.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float CameraOrbitSpeed = 2.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	bool bInvertY = false;

	virtual void Tick(float DeltaTime) override;
	virtual void BeginPlay() override;
	virtual void SetupInputComponent() override;

	UFUNCTION(BlueprintCallable, Category = "Control")
	void SetControlledShovel(APowerShovelActor* Shovel);

protected:
	void Input_Swing(float Value);
	void Input_Hoist(float Value);
	void Input_Crowd(float Value);
	void Input_PropelLeft(float Value);
	void Input_PropelRight(float Value);
	void Input_CameraYaw(float Value);
	void Input_CameraPitch(float Value);
	void Input_CameraZoom(float Value);
	void Input_Dump();
	void Input_Dig();

	void UpdateCamera(float DeltaTime);
	void UpdateInputSmoothing(float DeltaTime);

private:
	float RawSwingInput = 0.0f;
	float RawHoistInput = 0.0f;
	float RawCrowdInput = 0.0f;
	float RawPropelLeft = 0.0f;
	float RawPropelRight = 0.0f;

	float SmoothedSwing = 0.0f;
	float SmoothedHoist = 0.0f;
	float SmoothedCrowd = 0.0f;
	float SmoothedPropelLeft = 0.0f;
	float SmoothedPropelRight = 0.0f;

	float CameraYawAngle = 0.0f;
	float CameraPitchAngle = -20.0f;
	float TargetCameraDistance = 1500.0f;
	float CurrentCameraDistance = 1500.0f;

	bool bIsDigging = false;
};
