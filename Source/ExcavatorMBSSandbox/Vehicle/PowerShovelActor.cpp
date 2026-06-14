#include "Vehicle/PowerShovelActor.h"
#include "Bucket/BucketComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "DrawDebugHelpers.h"

APowerShovelActor::APowerShovelActor()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;

	RootScene = CreateDefaultSubobject<USceneComponent>(TEXT("RootScene"));
	RootComponent = RootScene;

	UndercarriageMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("UndercarriageMesh"));
	UndercarriageMesh->SetupAttachment(RootScene);
	UndercarriageMesh->SetCollisionProfileName(TEXT("BlockAll"));

	SwingFrameMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("SwingFrameMesh"));
	SwingFrameMesh->SetupAttachment(RootScene);

	BoomMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("BoomMesh"));
	BoomMesh->SetupAttachment(SwingFrameMesh);

	DipperStickMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("DipperStickMesh"));
	DipperStickMesh->SetupAttachment(BoomMesh);

	BucketComponent = CreateDefaultSubobject<UBucketComponent>(TEXT("BucketComponent"));
	BucketComponent->SetupAttachment(DipperStickMesh);

	MBSSolver = CreateDefaultSubobject<UMBSSolver>(TEXT("MBSSolver"));

	bIsInitialized = false;
	TotalPayloadMass = 0.0f;

	SwingInput = 0.0f;
	HoistInput = 0.0f;
	CrowdInput = 0.0f;
	PropelLeftInput = 0.0f;
	PropelRightInput = 0.0f;

	bIsEmergencyBraking = false;
	bIsInRecoveryMode = false;
	PrevSwingInput = 0.0f;
	PrevHoistInput = 0.0f;
	PrevCrowdInput = 0.0f;
	EmergencyBrakeTimer = 0.0f;
	StableStateTimer = 0.0f;
}

void APowerShovelActor::OnConstruction(const FTransform& Transform)
{
	Super::OnConstruction(Transform);

	FPowerShovelConfig& Config = ShovelConfig;
}

void APowerShovelActor::BeginPlay()
{
	Super::BeginPlay();
	InitializeShovel();
}

void APowerShovelActor::InitializeShovel()
{
	if (bIsInitialized) return;

	SetupMBS();

	MBSSolver->FixedTimestep = ShovelConfig.FixedTimestep;
	MBSSolver->Gravity = FVector(0, 0, -981.0f);
	MBSSolver->Initialize();

	bIsInitialized = true;

	UpdateMeshesFromMBS();
}

void APowerShovelActor::SetupMBS()
{
	FPowerShovelConfig& Cfg = ShovelConfig;
	FVector ActorLoc = GetActorLocation();
	FQuat ActorRot = GetActorQuat();

	UndercarriageBody = MBSSolver->AddRigidBody(
		TEXT("Undercarriage"), nullptr,
		FTransform(FRotator::ZeroRotator, FVector::ZeroVector)
	);
	UndercarriageBody->Mass = Cfg.UndercarriageMass;
	UndercarriageBody->CenterOfMass = FVector(0, 0, -100.0f);
	UndercarriageBody->InertiaDiagonal = FVector(5000000.0f, 5000000.0f, 3000000.0f);
	UndercarriageBody->State.Position = ActorLoc;
	UndercarriageBody->State.Rotation = ActorRot;

	SwingFrameBody = MBSSolver->AddRigidBody(
		TEXT("SwingFrame"), UndercarriageBody,
		FTransform(FRotator::ZeroRotator, FVector(0, 0, 300.0f))
	);
	SwingFrameBody->Mass = Cfg.SwingFrameMass;
	SwingFrameBody->CenterOfMass = FVector(-300.0f, 0, 50.0f);
	SwingFrameBody->InertiaDiagonal = FVector(2000000.0f, 2000000.0f, 1500000.0f);

	SwingJoint = MBSSolver->AddJoint(
		TEXT("SwingJoint"), EMBSJointType::Revolute,
		UndercarriageBody, SwingFrameBody,
		FVector(0, 0, 300.0f),
		FVector(0, 0, 0),
		EMBSJointAxis::Z
	);
	SwingJoint->MaxTorque = Cfg.SwingMaxTorque;
	SwingJoint->MaxVelocity = Cfg.SwingMaxVelocity;
	SwingJoint->CoulombFrictionTorque = Cfg.SwingFriction;
	SwingJoint->ViscousFrictionCoeff = 10000.0f;

	BoomBody = MBSSolver->AddRigidBody(
		TEXT("Boom"), SwingFrameBody,
		FTransform(FRotator(45.0f, 0, 0), FVector(0, 0, 600.0f))
	);
	BoomBody->Mass = Cfg.BoomMass;
	BoomBody->CenterOfMass = FVector(Cfg.BoomLength * 0.4f, 0, 0);
	BoomBody->InertiaDiagonal = FVector(500000.0f, 800000.0f, 800000.0f);

	BoomHingeJoint = MBSSolver->AddJoint(
		TEXT("BoomHinge"), EMBSJointType::Revolute,
		SwingFrameBody, BoomBody,
		FVector(0, 0, 600.0f),
		FVector(0, 0, 0),
		EMBSJointAxis::Y
	);
	BoomHingeJoint->bEnableLimits = true;
	BoomHingeJoint->LowerLimit = Cfg.BoomAngleMin;
	BoomHingeJoint->UpperLimit = Cfg.BoomAngleMax;
	BoomHingeJoint->MaxTorque = 5000000.0f;
	BoomHingeJoint->CoulombFrictionTorque = 20000.0f;
	BoomHingeJoint->ViscousFrictionCoeff = 5000.0f;
	BoomHingeJoint->SetJointPosition(45.0f);

	DipperStickBody = MBSSolver->AddRigidBody(
		TEXT("DipperStick"), BoomBody,
		FTransform(FRotator::ZeroRotator, FVector(Cfg.BoomLength, 0, 0))
	);
	DipperStickBody->Mass = Cfg.DipperStickMass;
	DipperStickBody->CenterOfMass = FVector(Cfg.DipperStickLength * 0.5f, 0, 0);
	DipperStickBody->InertiaDiagonal = FVector(200000.0f, 300000.0f, 300000.0f);

	CrowdPrismaticJoint = MBSSolver->AddJoint(
		TEXT("CrowdJoint"), EMBSJointType::Prismatic,
		BoomBody, DipperStickBody,
		FVector(Cfg.BoomLength, 0, 0),
		FVector(0, 0, 0),
		EMBSJointAxis::X
	);
	CrowdPrismaticJoint->bEnableLimits = true;
	CrowdPrismaticJoint->LowerLimit = Cfg.CrowdMin;
	CrowdPrismaticJoint->UpperLimit = Cfg.CrowdMax;
	CrowdPrismaticJoint->MaxTorque = Cfg.CrowdMaxForce;
	CrowdPrismaticJoint->MaxVelocity = Cfg.CrowdMaxVelocity;
	CrowdPrismaticJoint->CoulombFrictionTorque = 5000.0f;
	CrowdPrismaticJoint->ViscousFrictionCoeff = 2000.0f;

	BucketBody = MBSSolver->AddRigidBody(
		TEXT("Bucket"), DipperStickBody,
		FTransform(FRotator::ZeroRotator, FVector(Cfg.DipperStickLength, 0, 0))
	);
	BucketBody->Mass = Cfg.BucketMass;
	BucketBody->CenterOfMass = FVector(150.0f, 0, -100.0f);
	BucketBody->InertiaDiagonal = FVector(100000.0f, 150000.0f, 120000.0f);

	BucketPinJoint = MBSSolver->AddJoint(
		TEXT("BucketPin"), EMBSJointType::Revolute,
		DipperStickBody, BucketBody,
		FVector(Cfg.DipperStickLength, 0, 0),
		FVector(0, 0, 0),
		EMBSJointAxis::Y
	);
	BucketPinJoint->bEnableLimits = true;
	BucketPinJoint->LowerLimit = -30.0f;
	BucketPinJoint->UpperLimit = 60.0f;
	BucketPinJoint->MaxTorque = 2000000.0f;
	BucketPinJoint->CoulombFrictionTorque = 10000.0f;
	BucketPinJoint->ViscousFrictionCoeff = 3000.0f;

	HoistCableSystem = NewObject<UMBSCablePulleySystem>(MBSSolver);
	HoistCableSystem->ConstraintName = TEXT("HoistCable");
	HoistCableSystem->CableTotalLength = 5000.0f;
	HoistCableSystem->CableStiffness = 5000000.0f;
	HoistCableSystem->CableDamping = 20000.0f;
	HoistCableSystem->DrumRadius = Cfg.HoistDrumRadius;
	HoistCableSystem->DrumInertia = 500.0f;
	HoistCableSystem->MechanicalAdvantage = 2;

	FMBSPulley Pulley0;
	Pulley0.PulleyName = TEXT("DrumPulley");
	Pulley0.AnchorPoint = FVector(-200.0f, 0, 700.0f);
	Pulley0.AttachedBody = SwingFrameBody;
	Pulley0.Radius = 200.0f;
	HoistCableSystem->Pulleys.Add(Pulley0);

	FMBSPulley Pulley1;
	Pulley1.PulleyName = TEXT("BoomTipPulley");
	Pulley1.AnchorPoint = FVector(Cfg.BoomLength, 0, 200.0f);
	Pulley1.AttachedBody = BoomBody;
	Pulley1.Radius = 150.0f;
	HoistCableSystem->Pulleys.Add(Pulley1);

	FMBSPulley Pulley2;
	Pulley2.PulleyName = TEXT("BucketPulley");
	Pulley2.AnchorPoint = FVector(100.0f, 0, 50.0f);
	Pulley2.AttachedBody = BucketBody;
	Pulley2.Radius = 100.0f;
	HoistCableSystem->Pulleys.Add(Pulley2);

	BoomHoistCylinder = NewObject<UMBSHydraulicCylinder>(MBSSolver);
	BoomHoistCylinder->ConstraintName = TEXT("BoomHoistCylinder");
	BoomHoistCylinder->MinLength = 1500.0f;
	BoomHoistCylinder->MaxLength = 2800.0f;
	BoomHoistCylinder->Stiffness = 1000000.0f;
	BoomHoistCylinder->Damping = 10000.0f;
	BoomHoistCylinder->bIsActuated = true;
	BoomHoistCylinder->MaxForce = 3000000.0f;
	BoomHoistCylinder->BodyA = SwingFrameBody;
	BoomHoistCylinder->BodyB = BoomBody;
	BoomHoistCylinder->AnchorOnA = FVector(500.0f, 0, 500.0f);
	BoomHoistCylinder->AnchorOnB = FVector(Cfg.BoomLength * 0.6f, 0, 100.0f);
	BoomHoistCylinder->PistonArea = 0.05f;
	BoomHoistCylinder->CurrentPressure = 20000000.0f;
}

void APowerShovelActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (!bIsInitialized) return;

	DetectEmergencyStop();
	PropagateEmergencyMode();

	ApplyControlInputs();

	if (bIsEmergencyBraking)
	{
		ApplyEmergencyBraking();
	}

	ApplyPropelForces();
	EnforceBodyVelocityLimits();
	EnforceGroundContact();

	HoistCableSystem->ComputeForces();
	HoistCableSystem->ApplyForces();
	HoistCableSystem->UpdateDrumDynamics(MBSSolver->FixedTimestep);

	BoomHoistCylinder->ComputeForces();
	BoomHoistCylinder->ApplyForces();

	MBSSolver->Step(DeltaTime);

	if (MBSSolver->CurrentState == EMBSSolverState::Emergency)
	{
		RollbackToStableState();
	}
	else if (MBSSolver->CurrentState == EMBSSolverState::Stable)
	{
		SaveStableState();
	}

	EnforceBodyVelocityLimits();
	EnforceGroundContact();

	UpdateMeshesFromMBS();
	UpdateDebugDraw();

	if (BucketComponent)
	{
		TotalPayloadMass = BucketComponent->ComputeTotalPayloadMass();
	}

	PrevSwingInput = SwingInput;
	PrevHoistInput = HoistInput;
	PrevCrowdInput = CrowdInput;
}

void APowerShovelActor::ApplyControlInputs()
{
	float SwingTorque = SwingInput * ShovelConfig.SwingMaxTorque;
	SwingJoint->SetJointTorque(SwingTorque);

	float CrowdForce = CrowdInput * ShovelConfig.CrowdMaxForce;
	CrowdPrismaticJoint->SetJointTorque(CrowdForce);

	float HoistTorque = HoistInput * ShovelConfig.HoistMaxForce * ShovelConfig.HoistDrumRadius;
	HoistCableSystem->SetDrumTorque(HoistTorque);

	float BoomVelocity = HoistInput * 0.5f;
	BoomHoistCylinder->DesiredVelocity = BoomVelocity * 100.0f;
	BoomHoistCylinder->CurrentPressure = FMath::Abs(HoistInput) * 30000000.0f + 10000000.0f;
}

void APowerShovelActor::ApplyPropelForces()
{
	float LeftForce = PropelLeftInput * 500000.0f;
	float RightForce = PropelRightInput * 500000.0f;

	FVector Forward = UndercarriageBody->State.Rotation.GetForwardVector();
	FVector Right = UndercarriageBody->State.Rotation.GetRightVector();

	FVector LeftTrackPos = UndercarriageBody->State.Position - Right * 150.0f;
	FVector RightTrackPos = UndercarriageBody->State.Position + Right * 150.0f;

	UndercarriageBody->AddForceAtPoint(Forward * LeftForce, LeftTrackPos);
	UndercarriageBody->AddForceAtPoint(Forward * RightForce, RightTrackPos);
}

void APowerShovelActor::UpdateMeshesFromMBS()
{
	if (UndercarriageBody && UndercarriageMesh)
	{
		UndercarriageMesh->SetWorldLocationAndRotation(
			UndercarriageBody->State.Position,
			UndercarriageBody->State.Rotation
		);
	}

	if (SwingFrameBody && SwingFrameMesh)
	{
		SwingFrameMesh->SetWorldLocationAndRotation(
			SwingFrameBody->State.Position,
			SwingFrameBody->State.Rotation
		);
	}

	if (BoomBody && BoomMesh)
	{
		BoomMesh->SetWorldLocationAndRotation(
			BoomBody->State.Position,
			BoomBody->State.Rotation
		);
	}

	if (DipperStickBody && DipperStickMesh)
	{
		DipperStickMesh->SetWorldLocationAndRotation(
			DipperStickBody->State.Position,
			DipperStickBody->State.Rotation
		);
	}

	if (BucketBody && BucketComponent)
	{
		BucketComponent->SetWorldLocationAndRotation(
			BucketBody->State.Position,
			BucketBody->State.Rotation
		);
	}
}

void APowerShovelActor::UpdateDebugDraw()
{
#if ENABLE_DRAW_DEBUG
	if (bShowDebugJoints)
	{
		UWorld* World = GetWorld();
		if (!World) return;

		if (SwingJoint)
		{
			FVector Pos = SwingFrameBody->State.Position;
			DrawDebugSphere(World, Pos, 50.0f, 16, FColor::Red, false, -1, 0, 2.0f);
		}

		if (BoomHingeJoint)
		{
			FVector Pos = BoomBody->State.Position;
			DrawDebugSphere(World, Pos, 40.0f, 16, FColor::Green, false, -1, 0, 2.0f);
		}

		if (BucketPinJoint)
		{
			FVector Pos = BucketBody->State.Position;
			DrawDebugSphere(World, Pos, 30.0f, 16, FColor::Blue, false, -1, 0, 2.0f);
		}

		if (bShowDebugForces)
		{
			if (HoistCableSystem)
			{
				for (int32 i = 0; i < HoistCableSystem->Pulleys.Num() - 1; i++)
				{
					FVector Pos0, Pos1;
					const FMBSPulley& P0 = HoistCableSystem->Pulleys[i];
					const FMBSPulley& P1 = HoistCableSystem->Pulleys[i + 1];

					if (P0.AttachedBody)
						P0.AttachedBody->TransformFromLocalToWorld(P0.AnchorPoint, Pos0);
					else Pos0 = P0.AnchorPoint;

					if (P1.AttachedBody)
						P1.AttachedBody->TransformFromLocalToWorld(P1.AnchorPoint, Pos1);
					else Pos1 = P1.AnchorPoint;

					DrawDebugLine(World, Pos0, Pos1, FColor::Silver, false, -1, 0, 3.0f);
				}
			}
		}
	}
#endif
}

void APowerShovelActor::SetSwingInput(float InInput)
{
	SwingInput = FMath::Clamp(InInput, -1.0f, 1.0f);
}

void APowerShovelActor::SetHoistInput(float InInput)
{
	HoistInput = FMath::Clamp(InInput, -1.0f, 1.0f);
}

void APowerShovelActor::SetCrowdInput(float InInput)
{
	CrowdInput = FMath::Clamp(InInput, -1.0f, 1.0f);
}

void APowerShovelActor::SetPropelInput(float Left, float Right)
{
	PropelLeftInput = FMath::Clamp(Left, -1.0f, 1.0f);
	PropelRightInput = FMath::Clamp(Right, -1.0f, 1.0f);
}

float APowerShovelActor::GetBucketPayload() const
{
	return TotalPayloadMass;
}

FTransform APowerShovelActor::GetBucketWorldTransform() const
{
	if (BucketBody)
	{
		return FTransform(BucketBody->State.Rotation, BucketBody->State.Position);
	}
	return FTransform::Identity;
}

float APowerShovelActor::GetSwingAngle() const
{
	if (SwingJoint) return SwingJoint->GetJointPosition();
	return 0.0f;
}

float APowerShovelActor::GetBoomAngle() const
{
	if (BoomHingeJoint) return BoomHingeJoint->GetJointPosition();
	return 0.0f;
}

float APowerShovelActor::GetCrowdPosition() const
{
	if (CrowdPrismaticJoint) return CrowdPrismaticJoint->GetJointPosition();
	return 0.0f;
}

float APowerShovelActor::GetHoistTension() const
{
	if (HoistCableSystem) return HoistCableSystem->GetCableTension();
	return 0.0f;
}

void APowerShovelActor::DetectEmergencyStop()
{
	const FPowerShovelConfig& Cfg = ShovelConfig;
	bool bEmergencyStop = false;

	float SwingDelta = FMath::Abs(SwingInput - PrevSwingInput);
	float HoistDelta = FMath::Abs(HoistInput - PrevHoistInput);
	float CrowdDelta = FMath::Abs(CrowdInput - PrevCrowdInput);

	bool bSwingRapidReverse = (SwingDelta > Cfg.EmergencyStopInputThreshold) &&
		(PrevSwingInput * SwingInput < -0.1f);
	bool bHoistRapidReverse = (HoistDelta > Cfg.EmergencyStopInputThreshold) &&
		(PrevHoistInput * HoistInput < -0.1f);
	bool bCrowdRapidReverse = (CrowdDelta > Cfg.EmergencyStopInputThreshold) &&
		(PrevCrowdInput * CrowdInput < -0.1f);

	float SwingVel = SwingJoint ? FMath::Abs(SwingJoint->GetJointVelocity()) : 0.0f;
	float CrowdVel = CrowdPrismaticJoint ? FMath::Abs(CrowdPrismaticJoint->GetJointVelocity()) : 0.0f;

	bool bOverspeedJoint = (SwingVel > Cfg.EmergencyStopVelocityThreshold) ||
		(CrowdVel > Cfg.EmergencyStopVelocityThreshold);

	bEmergencyStop = bSwingRapidReverse || bHoistRapidReverse || bCrowdRapidReverse || bOverspeedJoint;

	if (bEmergencyStop && !bIsEmergencyBraking)
	{
		bIsEmergencyBraking = true;
		EmergencyBrakeTimer = 0.5f;
	}
	else if (bIsEmergencyBraking)
	{
		EmergencyBrakeTimer -= GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.016f;
		if (EmergencyBrakeTimer <= 0.0f)
		{
			bIsEmergencyBraking = false;
		}
	}
}

void APowerShovelActor::ApplyEmergencyBraking()
{
	const FPowerShovelConfig& Cfg = ShovelConfig;

	if (SwingJoint)
	{
		float SwingVel = SwingJoint->GetJointVelocity();
		float BrakeTorque = -FMath::Sign(SwingVel) * Cfg.SwingMaxTorque * Cfg.BrakingTorqueMultiplier;
		SwingJoint->SetJointTorque(BrakeTorque);
	}

	if (CrowdPrismaticJoint)
	{
		float CrowdVel = CrowdPrismaticJoint->GetJointVelocity();
		float BrakeForce = -FMath::Sign(CrowdVel) * Cfg.CrowdMaxForce * Cfg.BrakingTorqueMultiplier;
		CrowdPrismaticJoint->SetJointTorque(BrakeForce);
	}

	if (HoistCableSystem)
	{
		float CableVel = HoistCableSystem->ComputeCableVelocity();
		float BrakeTorque = -FMath::Sign(CableVel) * Cfg.HoistMaxForce * Cfg.HoistDrumRadius * Cfg.BrakingTorqueMultiplier;
		HoistCableSystem->SetDrumTorque(BrakeTorque);
	}

	if (BoomHoistCylinder)
	{
		BoomHoistCylinder->DesiredVelocity = 0.0f;
		BoomHoistCylinder->CurrentPressure = FMath::Min(BoomHoistCylinder->CurrentPressure * 1.5f, 35000000.0f);
	}
}

void APowerShovelActor::EnforceBodyVelocityLimits()
{
	const FPowerShovelConfig& Cfg = ShovelConfig;

	TArray<UMBSRigidBody*> Bodies = { UndercarriageBody, SwingFrameBody, BoomBody, DipperStickBody, BucketBody };

	for (UMBSRigidBody* Body : Bodies)
	{
		if (!Body) continue;

		FVector LinVel = Body->State.LinearVelocity;
		float LinSpeed = LinVel.Size();
		if (LinSpeed > Cfg.MaxBodyLinearVelocity)
		{
			Body->State.LinearVelocity = LinVel.GetSafeNormal() * Cfg.MaxBodyLinearVelocity;
		}
		if (Body->State.LinearVelocity.ContainsNaN())
		{
			Body->State.LinearVelocity = FVector::ZeroVector;
		}

		FVector AngVel = Body->State.AngularVelocity;
		float AngSpeed = AngVel.Size();
		if (AngSpeed > Cfg.MaxBodyAngularVelocity)
		{
			Body->State.AngularVelocity = AngVel.GetSafeNormal() * Cfg.MaxBodyAngularVelocity;
		}
		if (Body->State.AngularVelocity.ContainsNaN())
		{
			Body->State.AngularVelocity = FVector::ZeroVector;
		}

		if (Body->State.Position.ContainsNaN())
		{
			Body->State.Position = SavedUndercarriagePos;
		}
	}
}

void APowerShovelActor::EnforceGroundContact()
{
	if (!UndercarriageBody) return;

	const FPowerShovelConfig& Cfg = ShovelConfig;
	float CurrentZ = UndercarriageBody->State.Position.Z;

	if (CurrentZ < Cfg.BodyGroundZ)
	{
		float Penetration = Cfg.BodyGroundZ - CurrentZ;
		float ZVel = UndercarriageBody->State.LinearVelocity.Z;

		float SpringForce = Cfg.BodyPenaltySpringK * Penetration;
		float DampingForce = Cfg.BodyPenaltyDamping * FMath::Max(0.0f, -ZVel);

		UndercarriageBody->State.LinearVelocity.Z += (SpringForce + DampingForce) / FMath::Max(UndercarriageBody->Mass, 1.0f) * 0.001f;
		UndercarriageBody->State.Position.Z = Cfg.BodyGroundZ;
	}

	const float MaxLiftHeight = 500.0f;
	if (CurrentZ > Cfg.BodyGroundZ + MaxLiftHeight)
	{
		UndercarriageBody->State.Position.Z = Cfg.BodyGroundZ + MaxLiftHeight;
		UndercarriageBody->State.LinearVelocity.Z = FMath::Min(0.0f, UndercarriageBody->State.LinearVelocity.Z * 0.1f);
	}
}

void APowerShovelActor::PropagateEmergencyMode()
{
	bool bEmergency = (MBSSolver && MBSSolver->CurrentState == EMBSSolverState::Emergency) ||
		(MBSSolver && MBSSolver->CurrentState == EMBSSolverState::Recovery) ||
		bIsEmergencyBraking;

	TArray<UMBSJoint*> Joints = { SwingJoint, BoomHingeJoint, CrowdPrismaticJoint, BucketPinJoint };
	for (UMBSJoint* Joint : Joints)
	{
		if (Joint) Joint->SetEmergencyMode(bEmergency);
	}

	TArray<UMBSConstraint*> Constraints = { HoistCableSystem, BoomHoistCylinder };
	for (UMBSConstraint* Constraint : Constraints)
	{
		if (Constraint) Constraint->SetEmergencyMode(bEmergency);
	}

	bIsInRecoveryMode = (MBSSolver && MBSSolver->CurrentState == EMBSSolverState::Recovery);
}

void APowerShovelActor::SaveStableState()
{
	if (!UndercarriageBody) return;

	StableStateTimer += GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.016f;
	if (StableStateTimer < 0.2f) return;
	StableStateTimer = 0.0f;

	SavedUndercarriagePos = UndercarriageBody->State.Position;
	SavedUndercarriageRot = UndercarriageBody->State.Rotation;
	SavedUndercarriageLinVel = UndercarriageBody->State.LinearVelocity;
	SavedUndercarriageAngVel = UndercarriageBody->State.AngularVelocity;
}

void APowerShovelActor::RollbackToStableState()
{
	if (!UndercarriageBody) return;

	UndercarriageBody->State.Position = SavedUndercarriagePos;
	UndercarriageBody->State.Rotation = SavedUndercarriageRot;
	UndercarriageBody->State.LinearVelocity = SavedUndercarriageLinVel * 0.1f;
	UndercarriageBody->State.AngularVelocity = SavedUndercarriageAngVel * 0.1f;

	TArray<UMBSRigidBody*> ChildBodies = { SwingFrameBody, BoomBody, DipperStickBody, BucketBody };
	for (UMBSRigidBody* Body : ChildBodies)
	{
		if (!Body) continue;
		Body->State.LinearVelocity *= 0.05f;
		Body->State.AngularVelocity *= 0.05f;
	}

	TArray<UMBSJoint*> Joints = { SwingJoint, BoomHingeJoint, CrowdPrismaticJoint, BucketPinJoint };
	for (UMBSJoint* Joint : Joints)
	{
		if (Joint)
		{
			Joint->SetJointVelocity(Joint->GetJointVelocity() * 0.05f);
		}
	}
}
