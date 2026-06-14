#include "MBS/BucketIKSolver.h"
#include "MBS/CollisionZone.h"

UBucketIKSolver::UBucketIKSolver()
{
	BucketMass = 25000.0f;
	PayloadMass = 0.0f;
	PredictionTimeHorizon = 0.5f;
	NumPredictionSteps = 24;

	DHParams.Swing = FDHParam{ 0.0f, 1000.0f, 0.0f, PI / 2.0f, true, 0.0f };
	DHParams.BoomHinge = FDHParam{ PI / 4.0f, 0.0f, 6000.0f, 0.0f, true, 0.0f };
	DHParams.Crowd = FDHParam{ 0.0f, 0.0f, 5000.0f, 0.0f, false, 0.0f };
	DHParams.BucketPin = FDHParam{ 0.0f, 0.0f, 1500.0f, 0.0f, true, 0.0f };
	DHParams.TCPOffset = FVector(150.0f, 0.0f, -100.0f);
}

void UBucketIKSolver::InitializeForPowerShovel(float BoomLength, float DipperStickLength, float SwingHeight, float BoomPivotHeight)
{
	DHParams.Swing.D = SwingHeight;
	DHParams.Swing.Alpha = PI / 2.0f;
	DHParams.BoomHinge.A = BoomLength;
	DHParams.BoomHinge.D = BoomPivotHeight - SwingHeight;
	DHParams.BoomHinge.Alpha = 0.0f;
	DHParams.Crowd.A = DipperStickLength * 0.5f;
	DHParams.BucketPin.A = DipperStickLength * 0.5f;
}

TArray<FDHParam> UBucketIKSolver::GetDHParamArray() const
{
	TArray<FDHParam> Params;
	Params.Add(DHParams.Swing);
	Params.Add(DHParams.BoomHinge);
	Params.Add(DHParams.Crowd);
	Params.Add(DHParams.BucketPin);
	return Params;
}

FSpatialTransform UBucketIKSolver::GetTCPTransformInBaseFrame(const FPowerShovelJointState& JointState)
{
	TArray<FDHParam> DHArray = GetDHParamArray();
	TArray<float> JointPositions = JointState.GetPositions();

	FMatrix BaseToEnd = UDenavitHartenberg::ComputeForwardKinematics(DHArray, JointPositions);

	FMatrix TCPOffsetMatrix = UDenavitHartenberg::ComputeHomogeneousTransform(DHParams.TCPOffset, FQuat::Identity);
	FMatrix TCPMatrix = BaseToEnd * TCPOffsetMatrix;

	return UDenavitHartenberg::ExtractSpatialTransform(TCPMatrix);
}

FBucketTCPState UBucketIKSolver::ComputeTCPState(const FPowerShovelJointState& JointState, const FTransform& WorldBaseTransform)
{
	FBucketTCPState TCPState;

	FSpatialTransform BaseToTCP = GetTCPTransformInBaseFrame(JointState);

	FTransform WorldTCP = BaseToTCP.ToFTransform() * WorldBaseTransform;
	TCPState.WorldPosition = WorldTCP.GetLocation();
	TCPState.WorldRotation = WorldTCP.GetRotation();

	TArray<FDHParam> DHArray = GetDHParamArray();
	TArray<float> JointPositions = JointState.GetPositions();
	TArray<float> JointVels = JointState.GetVelocities();

	FSpatialVector SpatialTwist = UDenavitHartenberg::ComputeTwistFromJointVelocities(DHArray, JointPositions, JointVels);

	FVector BaseLinVel = SpatialTwist.Linear;
	FVector BaseAngVel = SpatialTwist.Angular;

	FVector WorldLinVel = WorldBaseTransform.TransformVector(BaseLinVel);
	FVector WorldAngVel = WorldBaseTransform.TransformVector(BaseAngVel);

	TCPState.LinearVelocity = WorldLinVel;
	TCPState.AngularVelocity = WorldAngVel;
	TCPState.Speed = WorldLinVel.Size();

	float TotalMass = BucketMass + PayloadMass;
	TCPState.KineticEnergy = 0.5f * TotalMass * TCPState.Speed * TCPState.Speed;
	TCPState.MomentumVector = WorldLinVel * TotalMass;

	return TCPState;
}

FMatrix UBucketIKSolver::ComputeCurrentJacobian(const FPowerShovelJointState& CurrentState)
{
	TArray<FDHParam> DHArray = GetDHParamArray();
	TArray<float> JointPositions = CurrentState.GetPositions();
	return UDenavitHartenberg::ComputeJacobian(DHArray, JointPositions);
}

bool UBucketIKSolver::IsInSingularity(const FPowerShovelJointState& CurrentState, float Threshold)
{
	FMatrix Jacobian = ComputeCurrentJacobian(CurrentState);
	return UDenavitHartenberg::CheckSingularity(Jacobian, Threshold);
}

TArray<float> UBucketIKSolver::ComputeJointVelocitiesForTCPVelocity(const FPowerShovelJointState& CurrentState, const FSpatialVector& DesiredTCPVelocity)
{
	TArray<FDHParam> DHArray = GetDHParamArray();
	TArray<float> JointPositions = CurrentState.GetPositions();
	return UDenavitHartenberg::ComputeJointVelocitiesFromTwist(DHArray, JointPositions, DesiredTCPVelocity);
}

float UBucketIKSolver::ComputeStoppingDistance(const FBucketTCPState& TCPState, float DecelerationLimit)
{
	float Speed = TCPState.Speed;
	if (Speed <= KINDA_SMALL_NUMBER) return 0.0f;
	return (Speed * Speed) / (2.0f * DecelerationLimit);
}

FPowerShovelJointState UBucketIKSolver::ComputeInverseKinematics(const FVector& TargetWorldPosition, const FTransform& WorldBaseTransform, const FPowerShovelJointState& CurrentState)
{
	FPowerShovelJointState IKResult = CurrentState;

	FVector TargetBasePos = WorldBaseTransform.InverseTransformPosition(TargetWorldPosition);

	float SwingAngle = FMath::Atan2(TargetBasePos.Y, TargetBasePos.X);
	float R = FMath::Sqrt(TargetBasePos.X * TargetBasePos.X + TargetBasePos.Y * TargetBasePos.Y);
	float Z = TargetBasePos.Z - DHParams.Swing.D;

	float BoomLength = DHParams.BoomHinge.A;
	float CrowdLength = DHParams.Crowd.A + DHParams.BucketPin.A;
	float DipperExtend = CurrentState.CrowdPosition;

	float D = FMath::Sqrt(R * R + Z * Z);
	float CosBoom = (BoomLength * BoomLength + D * D - CrowdLength * CrowdLength) / (2.0f * BoomLength * D);
	CosBoom = FMath::Clamp(CosBoom, -1.0f, 1.0f);

	float Gamma = FMath::Atan2(Z, R);
	float BoomAngle = Gamma + FMath::Acos(CosBoom);

	float CrowdAngleArg = (CrowdLength * CrowdLength + BoomLength * BoomLength - D * D) / (2.0f * CrowdLength * BoomLength);
	CrowdAngleArg = FMath::Clamp(CrowdAngleArg, -1.0f, 1.0f);

	float CrowdAngle = FMath::Acos(CrowdAngleArg) - PI / 2.0f;

	IKResult.SwingAngle = FMath::RadiansToDegrees(SwingAngle);
	IKResult.BoomAngle = FMath::RadiansToDegrees(BoomAngle);
	IKResult.BucketAngle = FMath::RadiansToDegrees(CrowdAngle);

	IKResult.SwingAngle = FMath::Clamp(IKResult.SwingAngle, -180.0f, 180.0f);
	IKResult.BoomAngle = FMath::Clamp(IKResult.BoomAngle, 10.0f, 85.0f);

	return IKResult;
}

TArray<FVector> UBucketIKSolver::PredictFuturePositions(const FVector& CurrentPos, const FVector& CurrentVel, const FVector& CurrentAccel, float TimeHorizon, int32 Steps)
{
	TArray<FVector> Positions;
	if (Steps <= 0) Steps = 1;

	float Dt = TimeHorizon / (float)Steps;

	for (int32 i = 0; i <= Steps; i++)
	{
		float T = i * Dt;
		FVector PredPos = CurrentPos + CurrentVel * T + 0.5f * CurrentAccel * T * T;
		Positions.Add(PredPos);
	}

	return Positions;
}

float UBucketIKSolver::ComputePointToZoneDistance(const FVector& Point, const FCollisionZone& Zone)
{
	return Zone.DistanceToZone(Point);
}

bool UBucketIKSolver::CheckPointInZone(const FVector& Point, const FCollisionZone& Zone)
{
	return Zone.IsPointInsideZone(Point);
}

FTrajectoryPrediction UBucketIKSolver::PredictTrajectory(const FPowerShovelJointState& JointState, const FTransform& WorldBaseTransform, const TArray<FCollisionZone>& CollisionZones)
{
	FTrajectoryPrediction Prediction;
	Prediction.PredictionTimeHorizon = PredictionTimeHorizon;
	Prediction.NumPredictionSteps = NumPredictionSteps;

	FBucketTCPState CurrentTCP = ComputeTCPState(JointState, WorldBaseTransform);

	TArray<FDHParam> DHArray = GetDHParamArray();
	TArray<float> JointPositions = JointState.GetPositions();
	TArray<float> JointVels = JointState.GetVelocities();
	FMatrix Jacobian = ComputeCurrentJacobian(JointState);

	FVector TCPAccel = FVector::ZeroVector;
	for (int32 i = 0; i < JointVels.Num() && i < 3; i++)
	{
		FVector4 Col = Jacobian.GetColumn(i);
		TCPAccel += FVector(Col.X, Col.Y, Col.Z) * (JointVels[i] * JointVels[i] * 0.01f);
	}

	Prediction.PredictedPositions = PredictFuturePositions(
		CurrentTCP.WorldPosition,
		CurrentTCP.LinearVelocity,
		TCPAccel,
		PredictionTimeHorizon,
		NumPredictionSteps
	);

	Prediction.bWillCollide = false;
	Prediction.TimeToCollision = -1.0f;
	Prediction.MinimumDistance = FLT_MAX;
	Prediction.ClosestApproachPoint = Prediction.PredictedPositions[0];

	float Dt = PredictionTimeHorizon / (float)NumPredictionSteps;

	for (int32 StepIdx = 0; StepIdx < Prediction.PredictedPositions.Num(); StepIdx++)
	{
		const FVector& Pos = Prediction.PredictedPositions[StepIdx];
		float CurrentTime = StepIdx * Dt;

		float MinDistThisStep = FLT_MAX;

		for (const FCollisionZone& Zone : CollisionZones)
		{
			if (Zone.bIsEnabled)
			{
				bool bInside = CheckPointInZone(Pos + FVector(0, 0, 50));
				float Dist = ComputePointToZoneDistance(Pos);

				if (Dist < MinDistThisStep)
				{
					MinDistThisStep = Dist;
				}

				if (Dist < Prediction.MinimumDistance)
				{
					Prediction.MinimumDistance = Dist;
					Prediction.ClosestApproachPoint = Pos;
				}

				if (bInside || Dist < Zone.WarningRadius)
				{
					if (!Prediction.bWillCollide)
					{
						Prediction.bWillCollide = true;
						Prediction.TimeToCollision = CurrentTime;
					}
				}
			}
		}
	}

	return Prediction;
}
