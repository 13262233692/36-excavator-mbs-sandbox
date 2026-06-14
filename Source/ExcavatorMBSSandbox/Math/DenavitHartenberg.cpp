#include "Math/DenavitHartenberg.h"

UDenavitHartenberg::UDenavitHartenberg()
{
}

FMatrix UDenavitHartenberg::ComputeDHTransform(float Theta, float D, float A, float Alpha)
{
	float CosTheta = FMath::Cos(Theta);
	float SinTheta = FMath::Sin(Theta);
	float CosAlpha = FMath::Cos(Alpha);
	float SinAlpha = FMath::Sin(Alpha);

	return FMatrix(
		FVector(CosTheta, -SinTheta * CosAlpha, SinTheta * SinAlpha),
		FVector(SinTheta, CosTheta * CosAlpha, -CosTheta * SinAlpha),
		FVector(0.0f, SinAlpha, CosAlpha),
		FVector(A * CosTheta, A * SinTheta, D)
	);
}

FMatrix UDenavitHartenberg::ComputeDHTransformFromParam(const FDHParam& Param, float JointValue)
{
	float Theta = Param.Theta;
	float D = Param.D;

	if (Param.bIsRevolute)
	{
		Theta += JointValue + Param.JointOffset;
	}
	else
	{
		D += JointValue + Param.JointOffset;
	}

	return ComputeDHTransform(Theta, D, Param.A, Param.Alpha);
}

FMatrix UDenavitHartenberg::ComputeForwardKinematics(const TArray<FDHParam>& Params, const TArray<float>& JointValues)
{
	FMatrix Result = FMatrix::Identity;

	int32 NumJoints = FMath::Min(Params.Num(), JointValues.Num());
	for (int32 i = 0; i < NumJoints; i++)
	{
		FMatrix JointTransform = ComputeDHTransformFromParam(Params[i], JointValues[i]);
		Result = Result * JointTransform;
	}

	return Result;
}

FSpatialTransform UDenavitHartenberg::ComputeForwardKinematicsSpatial(const TArray<FDHParam>& Params, const TArray<float>& JointValues)
{
	FMatrix HomoTransform = ComputeForwardKinematics(Params, JointValues);
	return ExtractSpatialTransform(HomoTransform);
}

FMatrix UDenavitHartenberg::ComputeHomogeneousTransform(const FVector& Position, const FQuat& Rotation)
{
	FMatrix RotMatrix = Rotation.ToMatrix();
	return FMatrix(
		FVector(RotMatrix.M[0][0], RotMatrix.M[0][1], RotMatrix.M[0][2]),
		FVector(RotMatrix.M[1][0], RotMatrix.M[1][1], RotMatrix.M[1][2]),
		FVector(RotMatrix.M[2][0], RotMatrix.M[2][1], RotMatrix.M[2][2]),
		FVector(Position.X, Position.Y, Position.Z)
	);
}

TArray<FMatrix> UDenavitHartenberg::ComputeAllLinkTransforms(const TArray<FDHParam>& Params, const TArray<float>& JointValues)
{
	TArray<FMatrix> Transforms;
	FMatrix Current = FMatrix::Identity;
	Transforms.Add(Current);

	int32 NumJoints = FMath::Min(Params.Num(), JointValues.Num());
	for (int32 i = 0; i < NumJoints; i++)
	{
		FMatrix JointTransform = ComputeDHTransformFromParam(Params[i], JointValues[i]);
		Current = Current * JointTransform;
		Transforms.Add(Current);
	}

	return Transforms;
}

FMatrix UDenavitHartenberg::ComputeJacobian(const TArray<FDHParam>& Params, const TArray<float>& JointValues)
{
	int32 NumJoints = FMath::Min(Params.Num(), JointValues.Num());
	if (NumJoints == 0) return FMatrix::Identity;

	TArray<FMatrix> LinkTransforms = ComputeAllLinkTransforms(Params, JointValues);
	FMatrix EndEffectorTransform = LinkTransforms.Last();
	FVector PE = GetOrigin(EndEffectorTransform);

	FMatrix Jacobian = FMatrix::Identity;

	for (int32 i = 0; i < NumJoints; i++)
	{
		FMatrix LinkTransform = LinkTransforms[i];
		FVector Zi = GetZAxis(LinkTransform);
		FVector Oi = GetOrigin(LinkTransform);

		FVector ColumnLinear;
		FVector ColumnAngular;

		if (Params[i].bIsRevolute)
		{
			ColumnAngular = Zi;
			ColumnLinear = FVector::CrossProduct(Zi, PE - Oi);
		}
		else
		{
			ColumnAngular = FVector::ZeroVector;
			ColumnLinear = Zi;
		}

		Jacobian.SetColumn(i, FVector4(ColumnLinear.X, ColumnLinear.Y, ColumnLinear.Z, 0.0f));
		Jacobian.SetColumn(i + 3, FVector4(ColumnAngular.X, ColumnAngular.Y, ColumnAngular.Z, 0.0f));
	}

	return Jacobian;
}

FSpatialVector UDenavitHartenberg::ComputeTwistFromJointVelocities(const TArray<FDHParam>& Params, const TArray<float>& JointValues, const TArray<float>& JointVelocities)
{
	FMatrix Jacobian = ComputeJacobian(Params, JointValues);
	int32 NumJoints = FMath::Min(Params.Num(), JointVelocities.Num());

	FVector LinearVel = FVector::ZeroVector;
	FVector AngularVel = FVector::ZeroVector;

	for (int32 i = 0; i < NumJoints; i++)
	{
		FVector4 ColumnLin = Jacobian.GetColumn(i);
		FVector4 ColumnAng = Jacobian.GetColumn(i + 3);
		LinearVel += FVector(ColumnLin.X, ColumnLin.Y, ColumnLin.Z) * JointVelocities[i];
		AngularVel += FVector(ColumnAng.X, ColumnAng.Y, ColumnAng.Z) * JointVelocities[i];
	}

	return FSpatialVector(AngularVel, LinearVel);
}

TArray<float> UDenavitHartenberg::ComputeJointVelocitiesFromTwist(const TArray<FDHParam>& Params, const TArray<float>& JointValues, const FSpatialVector& DesiredTwist)
{
	int32 NumJoints = FMath::Min(Params.Num(), JointValues.Num());
	TArray<float> JointVels;
	JointVels.Init(0.0f, NumJoints);

	FMatrix Jacobian = ComputeJacobian(Params, JointValues);

	if (NumJoints == 6)
	{
		float Det = Jacobian.Determinant();
		if (FMath::Abs(Det) > KINDA_SMALL_NUMBER)
		{
			FMatrix JInverse = Jacobian.Inverse();
			for (int32 i = 0; i < NumJoints; i++)
			{
				FVector4 Row = JInverse.GetRow(i);
				FVector4 RowAng = JInverse.GetRow(i + 3);
				JointVels[i] =
					Row.X * DesiredTwist.Linear.X + Row.Y * DesiredTwist.Linear.Y + Row.Z * DesiredTwist.Linear.Z +
					RowAng.X * DesiredTwist.Angular.X + RowAng.Y * DesiredTwist.Angular.Y + RowAng.Z * DesiredTwist.Angular.Z;
			}
		}
	}
	else
	{
		FMatrix JTranspose = Jacobian.GetTransposed();
		FMatrix JJt = Jacobian * JTranspose;
		float Det = JJt.Determinant();
		if (FMath::Abs(Det) > KINDA_SMALL_NUMBER)
		{
			FMatrix JJtInv = JJt.Inverse();
			FMatrix JPseudoInv = JTranspose * JJtInv;

			for (int32 i = 0; i < NumJoints; i++)
			{
				FVector4 Row = JPseudoInv.GetRow(i);
				FVector4 RowAng = JPseudoInv.GetRow(i + 3);
				JointVels[i] =
					Row.X * DesiredTwist.Linear.X + Row.Y * DesiredTwist.Linear.Y + Row.Z * DesiredTwist.Linear.Z +
					RowAng.X * DesiredTwist.Angular.X + RowAng.Y * DesiredTwist.Angular.Y + RowAng.Z * DesiredTwist.Angular.Z;
			}
		}
	}

	return JointVels;
}

FVector UDenavitHartenberg::ExtractPosition(const FMatrix& Transform)
{
	return FVector(Transform.M[3][0], Transform.M[3][1], Transform.M[3][2]);
}

FQuat UDenavitHartenberg::ExtractRotation(const FMatrix& Transform)
{
	FMatrix RotMatrix(
		FVector(Transform.M[0][0], Transform.M[0][1], Transform.M[0][2]),
		FVector(Transform.M[1][0], Transform.M[1][1], Transform.M[1][2]),
		FVector(Transform.M[2][0], Transform.M[2][1], Transform.M[2][2]),
		FVector::ZeroVector
	);
	return FQuat(RotMatrix);
}

float UDenavitHartenberg::WrapAngle(float Angle)
{
	while (Angle > PI) Angle -= 2.0f * PI;
	while (Angle < -PI) Angle += 2.0f * PI;
	return Angle;
}

FVector UDenavitHartenberg::ComputeTCPVelocity(const FMatrix& Jacobian, const TArray<float>& JointVelocities)
{
	FVector Velocity = FVector::ZeroVector;
	for (int32 i = 0; i < JointVelocities.Num() && i < 3; i++)
	{
		FVector4 Column = Jacobian.GetColumn(i);
		Velocity += FVector(Column.X, Column.Y, Column.Z) * JointVelocities[i];
	}
	return Velocity;
}

bool UDenavitHartenberg::CheckSingularity(const FMatrix& Jacobian, float Threshold)
{
	float Det = Jacobian.Determinant();
	return FMath::Abs(Det) < Threshold;
}

FMatrix UDenavitHartenberg::InverseHomogeneous(const FMatrix& Transform)
{
	FMatrix RotPart = Transform.ExtractRotation();
	FVector Pos = ExtractPosition(Transform);
	FMatrix RotTranspose = RotPart.GetTransposed();
	FVector NewPos = -(RotTranspose.TransformVector(Pos));
	return FMatrix(
		FVector(RotTranspose.M[0][0], RotTranspose.M[0][1], RotTranspose.M[0][2]),
		FVector(RotTranspose.M[1][0], RotTranspose.M[1][1], RotTranspose.M[1][2]),
		FVector(RotTranspose.M[2][0], RotTranspose.M[2][1], RotTranspose.M[2][2]),
		FVector(NewPos.X, NewPos.Y, NewPos.Z)
	);
}

FSpatialTransform UDenavitHartenberg::ExtractSpatialTransform(const FMatrix& Homogeneous)
{
	FQuat Rot = ExtractRotation(Homogeneous);
	FVector Pos = ExtractPosition(Homogeneous);
	return FSpatialTransform(Rot, Pos);
}

FVector UDenavitHartenberg::GetZAxis(const FMatrix& Transform)
{
	return FVector(Transform.M[2][0], Transform.M[2][1], Transform.M[2][2]).GetSafeNormal();
}

FVector UDenavitHartenberg::GetOrigin(const FMatrix& Transform)
{
	return ExtractPosition(Transform);
}
