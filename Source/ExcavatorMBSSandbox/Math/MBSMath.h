#pragma once

#include "CoreMinimal.h"
#include "Math/Vector.h"
#include "Math/Quat.h"
#include "Math/Matrix.h"

namespace MBS
{

struct FSpatialVector
{
	FVector Top;
	FVector Bottom;

	FSpatialVector() : Top(FVector::ZeroVector), Bottom(FVector::ZeroVector) {}
	FSpatialVector(const FVector& InTop, const FVector& InBottom) : Top(InTop), Bottom(InBottom) {}

	static FSpatialVector Zero() { return FSpatialVector(FVector::ZeroVector, FVector::ZeroVector); }

	FSpatialVector operator+(const FSpatialVector& Other) const
	{
		return FSpatialVector(Top + Other.Top, Bottom + Other.Bottom);
	}

	FSpatialVector& operator+=(const FSpatialVector& Other)
	{
		Top += Other.Top;
		Bottom += Other.Bottom;
		return *this;
	}

	FSpatialVector operator-(const FSpatialVector& Other) const
	{
		return FSpatialVector(Top - Other.Top, Bottom - Other.Bottom);
	}

	FSpatialVector operator-() const
	{
		return FSpatialVector(-Top, -Bottom);
	}

	FSpatialVector operator*(float Scalar) const
	{
		return FSpatialVector(Top * Scalar, Bottom * Scalar);
	}

	FSpatialVector& operator*=(float Scalar)
	{
		Top *= Scalar;
		Bottom *= Scalar;
		return *this;
	}

	float Dot(const FSpatialVector& Other) const
	{
		return FVector::DotProduct(Top, Other.Top) + FVector::DotProduct(Bottom, Other.Bottom);
	}

	FSpatialVector CrossMotion(const FSpatialVector& V) const
	{
		return FSpatialVector(
			FVector::CrossProduct(Top, V.Top),
			FVector::CrossProduct(Bottom, V.Top) + FVector::CrossProduct(Top, V.Bottom)
		);
	}

	FSpatialVector CrossForce(const FSpatialVector& V) const
	{
		return FSpatialVector(
			FVector::CrossProduct(Top, V.Top) + FVector::CrossProduct(Bottom, V.Bottom),
			FVector::CrossProduct(Top, V.Bottom)
		);
	}
};

FORCEINLINE FSpatialVector operator*(float Scalar, const FSpatialVector& V)
{
	return V * Scalar;
}

struct FSpatialTransform
{
	FQuat Rotation;
	FVector Translation;

	FSpatialTransform() : Rotation(FQuat::Identity), Translation(FVector::ZeroVector) {}
	FSpatialTransform(const FQuat& InRot, const FVector& InTrans) : Rotation(InRot), Translation(InTrans) {}

	static FSpatialTransform Identity() { return FSpatialTransform(FQuat::Identity, FVector::ZeroVector); }

	FSpatialTransform Inverse() const
	{
		FQuat InvRot = Rotation.Inverse();
		return FSpatialTransform(InvRot, InvRot.RotateVector(-Translation));
	}

	FSpatialTransform operator*(const FSpatialTransform& Other) const
	{
		return FSpatialTransform(
			Rotation * Other.Rotation,
			Rotation.RotateVector(Other.Translation) + Translation
		);
	}

	FSpatialVector TransformMotion(const FSpatialVector& V) const
	{
		FVector RotTop = Rotation.RotateVector(V.Top);
		FVector RotBottom = Rotation.RotateVector(V.Bottom);
		return FSpatialVector(
			RotTop,
			RotBottom + FVector::CrossProduct(Translation, RotTop)
		);
	}

	FSpatialVector TransformForce(const FSpatialVector& F) const
	{
		FVector RotBottom = Rotation.RotateVector(F.Bottom);
		FVector RotTop = Rotation.RotateVector(F.Top);
		return FSpatialVector(
			RotTop + FVector::CrossProduct(Translation, RotBottom),
			RotBottom
		);
	}

	FVector TransformPoint(const FVector& P) const
	{
		return Rotation.RotateVector(P) + Translation;
	}

	FVector TransformVector(const FVector& V) const
	{
		return Rotation.RotateVector(V);
	}
};

struct FSpatialInertia
{
	float Mass;
	FVector CenterOfMass;
	FMatrix InertiaTensor;

	FSpatialInertia()
		: Mass(0.0f)
		, CenterOfMass(FVector::ZeroVector)
		, InertiaTensor(FMatrix::ZeroMatrix)
	{
	}

	FSpatialInertia(float InMass, const FVector& InCOM, const FMatrix& InInertia)
		: Mass(InMass)
		, CenterOfMass(InCOM)
		, InertiaTensor(InInertia)
	{
	}

	static FSpatialInertia FromBox(float InMass, const FVector& HalfExtents)
	{
		float dx = 2.0f * HalfExtents.X;
		float dy = 2.0f * HalfExtents.Y;
		float dz = 2.0f * HalfExtents.Z;
		float Ixx = InMass * (dy * dy + dz * dz) / 12.0f;
		float Iyy = InMass * (dx * dx + dz * dz) / 12.0f;
		float Izz = InMass * (dx * dx + dy * dy) / 12.0f;
		return FSpatialInertia(InMass, FVector::ZeroVector,
			FMatrix(
				FVector(Ixx, 0, 0),
				FVector(0, Iyy, 0),
				FVector(0, 0, Izz),
				FVector(0, 0, 0)
			));
	}

	static FSpatialInertia FromCylinder(float InMass, float Radius, float Height)
	{
		float Ixx = InMass * (3.0f * Radius * Radius + Height * Height) / 12.0f;
		float Iyy = Ixx;
		float Izz = InMass * Radius * Radius * 0.5f;
		return FSpatialInertia(InMass, FVector::ZeroVector,
			FMatrix(
				FVector(Ixx, 0, 0),
				FVector(0, Iyy, 0),
				FVector(0, 0, Izz),
				FVector(0, 0, 0)
			));
	}

	FSpatialVector Multiply(const FSpatialVector& V) const
	{
		FVector w = V.Top;
		FVector v = V.Bottom;

		FVector Iw = InertiaTensor.TransformVector(w);
		FVector h = FVector::CrossProduct(CenterOfMass, w);
		FVector m_v_plus_cross_w = Mass * (v + FVector::CrossProduct(w, CenterOfMass));

		return FSpatialVector(
			Iw + FVector::CrossProduct(CenterOfMass, m_v_plus_cross_w),
			m_v_plus_cross_w
		);
	}

	FSpatialInertia Transform(const FSpatialTransform& X) const
	{
		FMatrix R = X.Rotation.ToMatrix();
		FVector p = X.Translation;

		FMatrix Rt = R.GetTransposed();
		FMatrix I_new = R * InertiaTensor * Rt;

		FMatrix pcross(
			FVector(0, -p.Z, p.Y),
			FVector(p.Z, 0, -p.X),
			FVector(-p.Y, p.X, 0),
			FVector::ZeroVector
		);
		FMatrix pcross_t = pcross.GetTransposed();

		FMatrix newInertia = I_new + pcross * Mass * pcross_t;

		FVector newCOM = X.Rotation.RotateVector(CenterOfMass) + p;

		return FSpatialInertia(Mass, newCOM, newInertia);
	}
};

struct FArticulatedBodyInertia
{
	FMatrix Angular;
	FMatrix Linear;
	FMatrix Coupling;

	FArticulatedBodyInertia()
		: Angular(FMatrix::ZeroMatrix)
		, Linear(FMatrix::ZeroMatrix)
		, Coupling(FMatrix::ZeroMatrix)
	{
	}

	static FArticulatedBodyInertia FromSpatialInertia(const FSpatialInertia& I)
	{
		FArticulatedBodyInertia Abi;
		Abi.Angular = I.InertiaTensor;
		Abi.Linear = FMatrix(
			FVector(I.Mass, 0, 0),
			FVector(0, I.Mass, 0),
			FVector(0, 0, I.Mass),
			FVector::ZeroVector
		);
		Abi.Coupling = FMatrix(
			FVector(0, -I.Mass * I.CenterOfMass.Z, I.Mass * I.CenterOfMass.Y),
			FVector(I.Mass * I.CenterOfMass.Z, 0, -I.Mass * I.CenterOfMass.X),
			FVector(-I.Mass * I.CenterOfMass.Y, I.Mass * I.CenterOfMass.X, 0),
			FVector::ZeroVector
		);
		return Abi;
	}

	FSpatialVector Multiply(const FSpatialVector& V) const
	{
		return FSpatialVector(
			Angular.TransformVector(V.Top) + Coupling.TransformVector(V.Bottom),
			Coupling.GetTransposed().TransformVector(V.Top) + Linear.TransformVector(V.Bottom)
		);
	}

	FArticulatedBodyInertia operator+(const FArticulatedBodyInertia& Other) const
	{
		FArticulatedBodyInertia Result;
		Result.Angular = Angular + Other.Angular;
		Result.Linear = Linear + Other.Linear;
		Result.Coupling = Coupling + Other.Coupling;
		return Result;
	}

	FArticulatedBodyInertia& operator+=(const FArticulatedBodyInertia& Other)
	{
		Angular += Other.Angular;
		Linear += Other.Linear;
		Coupling += Other.Coupling;
		return *this;
	}
};

}
