#include "MBS/AntiCollisionGateway.h"

UAntiCollisionGateway::UAntiCollisionGateway()
{
	bGatewayEnabled = true;
	PredictionTimeHorizon = 0.5f;
	HardStopDeceleration = 3000.0f;
	AdvisorySpeedLimitFactor = 0.8f;
	WarningSpeedLimitFactor = 0.5f;
	CriticalSpeedLimitFactor = 0.2f;
	EmergencyTorqueLimitFactor = 0.3f;
	MinimumSafeDistance = 300.0f;
	MaxTCPVelocity = 2000.0f;
	TotalCheckTime = 0.0f;

	IKSolver = CreateDefaultSubobject<UBucketIKSolver>(TEXT("BucketIKSolver"));
}

void UAntiCollisionGateway::InitializeGateway(float BoomLength, float DipperStickLength, float SwingHeight, float BoomPivotHeight)
{
	if (IKSolver)
	{
		IKSolver->InitializeForPowerShovel(BoomLength, DipperStickLength, SwingHeight, BoomPivotHeight);
		IKSolver->PredictionTimeHorizon = PredictionTimeHorizon;
	}
}

ECollisionWarningLevel UAntiCollisionGateway::ComputeOverallWarningLevel(const FVector& TCPPos, const FVector& TCPVel)
{
	ECollisionWarningLevel HighestLevel = ECollisionWarningLevel::Normal;
	FName TriggeringZone = NAME_None;
	float MinDist = FLT_MAX;

	for (const FCollisionZone& Zone : CollisionZones)
	{
		if (Zone.bIsEnabled)
		{
			ECollisionWarningLevel Level = Zone.GetWarningLevel(TCPPos, TCPVel);
			float Dist = Zone.DistanceToZone(TCPPos);

			if (Level > HighestLevel)
			{
				HighestLevel = Level;
				TriggeringZone = Zone.ZoneName;
				MinDist = Dist;
			}
		}
	}

	CurrentCommand.TriggeringZone = TriggeringZone;
	Diagnostics.MinDistanceToZone = MinDist;
	Diagnostics.PredictedTimeToCollision = LastPrediction.TimeToCollision;

	return HighestLevel;
}

FGatewayControlCommand UAntiCollisionGateway::ComputeLimitsFromWarningLevel(ECollisionWarningLevel Level)
{
	FGatewayControlCommand Cmd;
	Cmd.WarningLevel = Level;

	switch (Level)
	{
	case ECollisionWarningLevel::Normal:
		Cmd.OverrideMode = EGatewayOverrideMode::None;
		Cmd.bOverrideInputs = false;
		Cmd.CommandAuthority = 1.0f;
		break;

	case ECollisionWarningLevel::Advisory:
		Cmd.OverrideMode = EGatewayOverrideMode::AdvisoryLimit;
		Cmd.SwingVelocityLimit = FLT_MAX;
		Cmd.CrowdVelocityLimit = FLT_MAX;
		Cmd.HoistVelocityLimit = FLT_MAX;
		Cmd.MaxReversalTorqueMultiplier = 1.0f;
		Cmd.bOverrideInputs = false;
		Cmd.CommandAuthority = AdvisorySpeedLimitFactor;
		break;

	case ECollisionWarningLevel::Warning:
		Cmd.OverrideMode = EGatewayOverrideMode::WarningLimit;
		Cmd.SwingVelocityLimit = 0.5f * WarningSpeedLimitFactor;
		Cmd.CrowdVelocityLimit = 500.0f * WarningSpeedLimitFactor;
		Cmd.HoistVelocityLimit = 500.0f * WarningSpeedLimitFactor;
		Cmd.MaxReversalTorqueMultiplier = 1.5f;
		Cmd.SwingTorqueLimit = FLT_MAX;
		Cmd.CrowdTorqueLimit = FLT_MAX;
		Cmd.HoistTorqueLimit = FLT_MAX;
		Cmd.bOverrideInputs = false;
		Cmd.CommandAuthority = WarningSpeedLimitFactor;
		break;

	case ECollisionWarningLevel::Critical:
		Cmd.OverrideMode = EGatewayOverrideMode::CriticalBrake;
		Cmd.SwingVelocityLimit = 0.2f * CriticalSpeedLimitFactor;
		Cmd.CrowdVelocityLimit = 200.0f * CriticalSpeedLimitFactor;
		Cmd.HoistVelocityLimit = 200.0f * CriticalSpeedLimitFactor;
		Cmd.MaxReversalTorqueMultiplier = 2.0f;
		Cmd.SwingTorqueLimit = 2000000.0f * EmergencyTorqueLimitFactor;
		Cmd.CrowdTorqueLimit = 2000000.0f * EmergencyTorqueLimitFactor;
		Cmd.HoistTorqueLimit = 2000000.0f * EmergencyTorqueLimitFactor;
		Cmd.bOverrideInputs = true;
		Cmd.CommandAuthority = CriticalSpeedLimitFactor;
		break;

	case ECollisionWarningLevel::Imminent:
		Cmd.OverrideMode = EGatewayOverrideMode::FullStop;
		Cmd.SwingVelocityLimit = 0.0f;
		Cmd.CrowdVelocityLimit = 0.0f;
		Cmd.HoistVelocityLimit = 0.0f;
		Cmd.MaxReversalTorqueMultiplier = 3.0f;
		Cmd.SwingTorqueLimit = 1000000.0f * EmergencyTorqueLimitFactor;
		Cmd.CrowdTorqueLimit = 1000000.0f * EmergencyTorqueLimitFactor;
		Cmd.HoistTorqueLimit = 1000000.0f * EmergencyTorqueLimitFactor;
		Cmd.bOverrideInputs = true;
		Cmd.CommandAuthority = 0.0f;
		break;

	default:
		break;
	}

	return Cmd;
}

float UAntiCollisionGateway::ComputeSafeSpeedForDistance(float Distance, float Deceleration)
{
	if (Distance <= MinimumSafeDistance)
	{
		return 0.0f;
	}
	float BrakingDist = Distance - MinimumSafeDistance;
	return FMath::Sqrt(2.0f * Deceleration * BrakingDist);
}

FVector UAntiCollisionGateway::ComputeSafeTCPVelocity(const FVector& DesiredVelocity, const FVector& ClosestPoint, float Distance)
{
	if (Distance < KINDA_SMALL_NUMBER)
	{
		return FVector::ZeroVector;
	}

	FVector DirToDanger = (ClosestPoint - LastTCPState.WorldPosition).GetSafeNormal();
	float ApproachSpeed = FVector::DotProduct(DesiredVelocity, DirToDanger);

	float SafeApproachSpeed = ComputeSafeSpeedForDistance(Distance, HardStopDeceleration);

	if (ApproachSpeed > SafeApproachSpeed)
	{
		float ExcessSpeed = ApproachSpeed - SafeApproachSpeed;
		FVector CorrectedVelocity = DesiredVelocity - DirToDanger * ExcessSpeed;

		float SafeSpeed = FMath::Min(CorrectedVelocity.Size(), MaxTCPVelocity);
		if (CorrectedVelocity.SizeSquared() > KINDA_SMALL_NUMBER)
		{
			return CorrectedVelocity.GetSafeNormal() * SafeSpeed;
		}
		return FVector::ZeroVector;
	}

	return DesiredVelocity;
}

FGatewayControlCommand UAntiCollisionGateway::ProcessSafetyCheck(
	const FPowerShovelJointState& CurrentJointState,
	const FTransform& WorldBaseTransform,
	const FPowerShovelJointState& DesiredJointState,
	float DeltaTime)
{
	double StartTime = FPlatformTime::Seconds();

	CurrentCommand = FGatewayControlCommand();
	Diagnostics.bGatewayActive = bGatewayEnabled;

	if (!bGatewayEnabled || !IKSolver)
	{
		Diagnostics.GateCheckCount++;
		return CurrentCommand;
	}

	LastTCPState = IKSolver->ComputeTCPState(CurrentJointState, WorldBaseTransform);

	Diagnostics.TCPSpeed = LastTCPState.Speed;
	Diagnostics.TCPKineticEnergy = LastTCPState.KineticEnergy;

	LastPrediction = IKSolver->PredictTrajectory(CurrentJointState, WorldBaseTransform, CollisionZones);

	float MinDist = UCollisionZoneLibrary::GetMinimumDistanceToAnyZone(CollisionZones, LastTCPState.WorldPosition);

	FVector ClosestApproachPoint = LastPrediction.ClosestApproachPoint;

	ECollisionWarningLevel WarningLevel = ComputeOverallWarningLevel(LastTCPState.WorldPosition, LastTCPState.LinearVelocity);

	if (LastPrediction.bWillCollide)
	{
		float PredictedTTC = LastPrediction.TimeToCollision;

		if (PredictedTTC > 0.0f && PredictedTTC < 0.1f)
		{
			WarningLevel = ECollisionWarningLevel::Imminent;
		}
		else if (PredictedTTC > 0.0f && PredictedTTC < 0.3f && WarningLevel < ECollisionWarningLevel::Critical)
		{
			WarningLevel = ECollisionWarningLevel::Critical;
		}
	}

	float StoppingDist = IKSolver->ComputeStoppingDistance(LastTCPState, HardStopDeceleration);
	if (MinDist < StoppingDist && MinDist < MinimumSafeDistance * 3.0f && WarningLevel < ECollisionWarningLevel::Warning)
	{
		WarningLevel = ECollisionWarningLevel::Warning;
	}

	CurrentCommand = ComputeLimitsFromWarningLevel(WarningLevel);

	if (CurrentCommand.bOverrideInputs && MinDist < FLT_MAX)
	{
		CurrentCommand.DesiredTCPVelocity = ComputeSafeTCPVelocity(
			LastTCPState.LinearVelocity,
			ClosestApproachPoint,
			MinDist
		);
	}

	double EndTime = FPlatformTime::Seconds();
	float CheckMs = (float)((EndTime - StartTime) * 1000.0);

	Diagnostics.GateCheckCount++;
	Diagnostics.LastCheckTime = CheckMs;
	TotalCheckTime += CheckMs;
	Diagnostics.AverageCheckTimeMs = TotalCheckTime / (float)Diagnostics.GateCheckCount;
	Diagnostics.MaxCheckTimeMs = FMath::Max(Diagnostics.MaxCheckTimeMs, CheckMs);

	if (CurrentCommand.OverrideMode > EGatewayOverrideMode::None)
	{
		Diagnostics.OverrideCount++;
	}

	if (CurrentCommand.OverrideMode >= EGatewayOverrideMode::CriticalBrake)
	{
		Diagnostics.EmergencyStopCount++;
	}

	return CurrentCommand;
}

FPowerShovelJointState UAntiCollisionGateway::ApplyGatewayCommand(
	const FPowerShovelJointState& OriginalCommand,
	const FGatewayControlCommand& GatewayCommand,
	const FPowerShovelJointState& CurrentState)
{
	FPowerShovelJointState Result = OriginalCommand;

	if (!bGatewayEnabled || GatewayCommand.OverrideMode == EGatewayOverrideMode::None)
	{
		return Result;
	}

	float Authority = GatewayCommand.CommandAuthority;
	if (Authority < 1.0f)
	{
		Result.SwingVelocity = FMath::Lerp(Result.SwingVelocity, CurrentState.SwingVelocity, 1.0f - Authority);
		Result.CrowdVelocity = FMath::Lerp(Result.CrowdVelocity, CurrentState.CrowdVelocity, 1.0f - Authority);
		Result.BoomVelocity = FMath::Lerp(Result.BoomVelocity, CurrentState.BoomVelocity, 1.0f - Authority);
		Result.BucketVelocity = FMath::Lerp(Result.BucketVelocity, CurrentState.BucketVelocity, 1.0f - Authority);
	}

	if (GatewayCommand.OverrideMode >= EGatewayOverrideMode::WarningLimit)
	{
		Result.SwingVelocity = FMath::Clamp(Result.SwingVelocity, -GatewayCommand.SwingVelocityLimit, GatewayCommand.SwingVelocityLimit);
		Result.CrowdVelocity = FMath::Clamp(Result.CrowdVelocity, -GatewayCommand.CrowdVelocityLimit, GatewayCommand.CrowdVelocityLimit);
		Result.BoomVelocity = FMath::Clamp(Result.BoomVelocity, -GatewayCommand.HoistVelocityLimit, GatewayCommand.HoistVelocityLimit);
	}

	if (GatewayCommand.OverrideMode >= EGatewayOverrideMode::CriticalBrake)
	{
		float CurSwingVel = CurrentState.SwingVelocity;
		float CurCrowdVel = CurrentState.CrowdVelocity;
		float CurBoomVel = CurrentState.BoomVelocity;

		if (FMath::Abs(CurSwingVel) > KINDA_SMALL_NUMBER)
		{
			Result.SwingVelocity = -FMath::Sign(CurSwingVel) * FMath::Min(FMath::Abs(CurSwingVel), GatewayCommand.SwingVelocityLimit * 2.0f);
		}
		if (FMath::Abs(CurCrowdVel) > KINDA_SMALL_NUMBER)
		{
			Result.CrowdVelocity = -FMath::Sign(CurCrowdVel) * FMath::Min(FMath::Abs(CurCrowdVel), GatewayCommand.CrowdVelocityLimit * 2.0f);
		}
		if (FMath::Abs(CurBoomVel) > KINDA_SMALL_NUMBER)
		{
			Result.BoomVelocity = -FMath::Sign(CurBoomVel) * FMath::Min(FMath::Abs(CurBoomVel), GatewayCommand.HoistVelocityLimit * 2.0f);
		}
	}

	if (GatewayCommand.OverrideMode >= EGatewayOverrideMode::FullStop)
	{
		Result.SwingVelocity = 0.0f;
		Result.CrowdVelocity = 0.0f;
		Result.BoomVelocity = 0.0f;
		Result.BucketVelocity = 0.0f;
	}

	return Result;
}

void UAntiCollisionGateway::AddCollisionZone(const FCollisionZone& Zone)
{
	CollisionZones.Add(Zone);
}

void UAntiCollisionGateway::RemoveCollisionZone(FName ZoneName)
{
	CollisionZones.RemoveAll([ZoneName](const FCollisionZone& Z) { return Z.ZoneName == ZoneName; });
}

void UAntiCollisionGateway::EnableCollisionZone(FName ZoneName, bool bEnable)
{
	for (FCollisionZone& Zone : CollisionZones)
	{
		if (Zone.ZoneName == ZoneName)
		{
			Zone.bIsEnabled = bEnable;
			break;
		}
	}
}

void UAntiCollisionGateway::DrawDebugZones(UWorld* World, float Duration)
{
	if (!World) return;

	for (const FCollisionZone& Zone : CollisionZones)
	{
		Zone.DrawDebugZone(World, Duration);
	}

	if (LastPrediction.PredictedPositions.Num() > 1)
	{
		for (int32 i = 0; i < LastPrediction.PredictedPositions.Num() - 1; i++)
		{
			FColor LineColor = LastPrediction.bWillCollide ? FColor::Red : FColor::Green;
			DrawDebugLine(World, LastPrediction.PredictedPositions[i], LastPrediction.PredictedPositions[i + 1],
				LineColor, false, Duration, 0, 3.0f);
		}

		for (int32 i = 0; i < LastPrediction.PredictedPositions.Num(); i++)
		{
			FColor PointColor = (i % 4 == 0) ? FColor::Yellow : FColor::White;
			DrawDebugSphere(World, LastPrediction.PredictedPositions[i], 15.0f, 8,
				PointColor, false, Duration, 0, 1.5f);
		}

		if (LastPrediction.bWillCollide)
		{
			DrawDebugSphere(World, LastPrediction.ClosestApproachPoint, 50.0f, 16,
				FColor::Red, false, Duration, 0, 4.0f);
		}
	}

	if (LastTCPState.Speed > KINDA_SMALL_NUMBER)
	{
		DrawDebugDirectionalArrow(World, LastTCPState.WorldPosition,
			LastTCPState.WorldPosition + LastTCPState.LinearVelocity * 0.1f,
			200.0f, FColor::Cyan, false, Duration, 0, 4.0f);
	}
}
