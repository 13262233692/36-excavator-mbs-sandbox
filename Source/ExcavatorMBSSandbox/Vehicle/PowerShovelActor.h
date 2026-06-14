#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MBS/MBSSolver.h"
#include "MBS/MBSConstraint.h"
#include "MBS/BucketIKSolver.h"
#include "MBS/AntiCollisionGateway.h"
#include "PowerShovelActor.generated.h"

class UStaticMeshComponent;
class UBucketComponent;

USTRUCT(BlueprintType)
struct FPowerShovelConfig
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mass")
	float UndercarriageMass = 450000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mass")
	float SwingFrameMass = 200000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mass")
	float BoomMass = 80000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mass")
	float DipperStickMass = 40000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mass")
	float BucketMass = 25000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Dimensions")
	float BoomLength = 2800.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Dimensions")
	float DipperStickLength = 2400.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Dimensions")
	float BucketVolume = 45.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Swing")
	float SwingMaxTorque = 5000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Swing")
	float SwingMaxVelocity = 0.15f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Swing")
	float SwingFriction = 50000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hoist")
	float HoistMaxForce = 2000000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hoist")
	float HoistMaxVelocity = 250.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hoist")
	float HoistDrumRadius = 150.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hoist")
	float HoistCableDiameter = 8.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Crowd")
	float CrowdMaxForce = 1500000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Crowd")
	float CrowdMaxVelocity = 200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boom")
	float BoomAngleMin = 30.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Boom")
	float BoomAngleMax = 65.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Crowd")
	float CrowdMin = -500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Crowd")
	float CrowdMax = 1800.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Physics")
	float FixedTimestep = 1.0f / 240.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float EmergencyStopInputThreshold = 0.7f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float EmergencyStopVelocityThreshold = 1.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float BrakingTorqueMultiplier = 2.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float MaxBodyLinearVelocity = 2000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float MaxBodyAngularVelocity = 5.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float BodyGroundZ = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float BodyPenaltySpringK = 50000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	float BodyPenaltyDamping = 10000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Collision")
	bool bEnableAntiCollisionGateway = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Collision")
	float AntiCollisionPredictionHorizon = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Collision")
	float GatewaySwingHeight = 3200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Collision")
	float GatewayBoomPivotHeight = 3200.0f;
};

UCLASS(Blueprintable, ClassGroup = (PowerShovel))
class EXCAVATORMBSSANDBOX_API APowerShovelActor : public AActor
{
	GENERATED_BODY()

public:
	APowerShovelActor();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Config")
	FPowerShovelConfig ShovelConfig;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Control")
	float SwingInput = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Control")
	float HoistInput = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Control")
	float CrowdInput = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Control")
	float PropelLeftInput = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Control")
	float PropelRightInput = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	USceneComponent* RootScene;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	UStaticMeshComponent* UndercarriageMesh;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	UStaticMeshComponent* SwingFrameMesh;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	UStaticMeshComponent* BoomMesh;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	UStaticMeshComponent* DipperStickMesh;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Components")
	UBucketComponent* BucketComponent;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSSolver* MBSSolver;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSRigidBody* UndercarriageBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSRigidBody* SwingFrameBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSRigidBody* BoomBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSRigidBody* DipperStickBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSRigidBody* BucketBody;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSJoint* SwingJoint;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSJoint* BoomHingeJoint;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSJoint* CrowdPrismaticJoint;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSJoint* BucketPinJoint;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSCablePulleySystem* HoistCableSystem;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|MBS")
	UMBSHydraulicCylinder* BoomHoistCylinder;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Anti-Collision")
	UAntiCollisionGateway* AntiCollisionGateway;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Anti-Collision")
	FPowerShovelJointState CurrentJointState;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Anti-Collision")
	FPowerShovelJointState DesiredJointState;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Debug")
	bool bShowDebugForces = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Power Shovel|Debug")
	bool bShowDebugJoints = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Stability")
	bool bIsEmergencyBraking = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Power Shovel|Stability")
	bool bIsInRecoveryMode = false;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	void InitializeShovel();

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	void SetSwingInput(float InInput);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	void SetHoistInput(float InInput);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	void SetCrowdInput(float InInput);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	void SetPropelInput(float Left, float Right);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	float GetBucketPayload() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	FTransform GetBucketWorldTransform() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	float GetSwingAngle() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	float GetBoomAngle() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	float GetCrowdPosition() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel")
	float GetHoistTension() const;

	UFUNCTION(BlueprintCallable, Category = "Power Shovel|Anti-Collision")
	UAntiCollisionGateway* GetAntiCollisionGateway() const { return AntiCollisionGateway; }

	UFUNCTION(BlueprintCallable, Category = "Power Shovel|Anti-Collision")
	void AddCollisionZone(const FCollisionZone& Zone);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel|Anti-Collision")
	void RemoveCollisionZone(FName ZoneName);

	UFUNCTION(BlueprintCallable, Category = "Power Shovel|Anti-Collision")
	void SetAntiCollisionGatewayEnabled(bool bEnabled);

	virtual void Tick(float DeltaTime) override;
	virtual void BeginPlay() override;

protected:
	virtual void OnConstruction(const FTransform& Transform) override;

	void SetupMBS();
	void UpdateMeshesFromMBS();
	void ApplyControlInputs();
	void ApplyPropelForces();
	void UpdateDebugDraw();

	void DetectEmergencyStop();
	void ApplyEmergencyBraking();
	void EnforceBodyVelocityLimits();
	void EnforceGroundContact();
	void PropagateEmergencyMode();
	void SaveStableState();
	void RollbackToStableState();

	void UpdateJointStatesFromMBS();
	void UpdateDesiredJointState();
	void RunAntiCollisionCheck(float DeltaTime);
	void ApplyGatewayLimitsToMBS(const FGatewayControlCommand& Command);
	void InitializeAntiCollisionSystem();

private:
	bool bIsInitialized = false;
	float TotalPayloadMass = 0.0f;

	float PrevSwingInput = 0.0f;
	float PrevHoistInput = 0.0f;
	float PrevCrowdInput = 0.0f;
	float EmergencyBrakeTimer = 0.0f;

	FVector SavedUndercarriagePos = FVector::ZeroVector;
	FQuat SavedUndercarriageRot = FQuat::Identity;
	FVector SavedUndercarriageLinVel = FVector::ZeroVector;
	FVector SavedUndercarriageAngVel = FVector::ZeroVector;
	float StableStateTimer = 0.0f;
};
