#include "HertzContactSolver.h"

UHertzContactSolver::UHertzContactSolver()
{
}

float UHertzContactSolver::ComputeCombinedModulus(float E1, float E2, float Nu1, float Nu2)
{
	float OneOverE = (1.0f - Nu1 * Nu1) / E1 + (1.0f - Nu2 * Nu2) / E2;
	return (OneOverE > KINDA_SMALL_NUMBER) ? 1.0f / OneOverE : 1.0e9f;
}

float UHertzContactSolver::ComputeCombinedRadius(float R1, float R2)
{
	if (R1 <= 0.0f || R2 <= 0.0f) return 0.0f;
	float OneOverR = 1.0f / R1 + 1.0f / R2;
	return (OneOverR > KINDA_SMALL_NUMBER) ? 1.0f / OneOverR : 0.0f;
}

float UHertzContactSolver::ComputeNormalForce(float Penetration, float CombinedModulus, float CombinedRadius)
{
	if (Penetration <= 0.0f || CombinedRadius <= 0.0f) return 0.0f;
	float Force = (4.0f / 3.0f) * CombinedModulus * FMath::Sqrt(CombinedRadius) * FMath::Pow(Penetration, 1.5f);
	return FMath::IsFinite(Force) ? Force : 0.0f;
}

float UHertzContactSolver::ComputeContactRadius(float Penetration, float CombinedRadius)
{
	if (Penetration <= 0.0f || CombinedRadius <= 0.0f) return 0.0f;
	return FMath::Sqrt(Penetration * CombinedRadius);
}

float UHertzContactSolver::ComputeMaxPressure(float NormalForce, float ContactRadius)
{
	if (ContactRadius <= KINDA_SMALL_NUMBER) return 0.0f;
	return (3.0f * NormalForce) / (2.0f * PI * ContactRadius * ContactRadius);
}

FVector UHertzContactSolver::ComputeMindlinShearForce(
	const FVector& TangentialDisplacement,
	float NormalForce,
	float CombinedModulus,
	float CombinedRadius,
	float FrictionCoeff)
{
	float DispMag = TangentialDisplacement.Size();
	if (DispMag < KINDA_SMALL_NUMBER || NormalForce <= KINDA_SMALL_NUMBER)
	{
		return FVector::ZeroVector;
	}

	float ContactRadius = FMath::Sqrt(3.0f * NormalForce * CombinedRadius / (4.0f * CombinedModulus));
	ContactRadius = FMath::Max(ContactRadius, 0.1f);

	float ShearModulus = CombinedModulus / (2.0f * (1.0f + 0.3f));

	float MaxTangentialForce = FrictionCoeff * NormalForce;

	float CriticalDisplacement = (16.0f * FrictionCoeff * NormalForce * ContactRadius)
		/ (3.0f * 8.0f * ShearModulus * ContactRadius * ContactRadius);

	FVector TangentDir = TangentialDisplacement.GetSafeNormal();

	if (DispMag < CriticalDisplacement)
	{
		float Stiffness = 8.0f * ShearModulus * ContactRadius;
		float ForceMag = Stiffness * DispMag;
		ForceMag = FMath::Min(ForceMag, MaxTangentialForce);
		return -TangentDir * ForceMag;
	}
	else
	{
		return -TangentDir * MaxTangentialForce;
	}
}

float UHertzContactSolver::ComputeHuntCrossleyDamping(
	float Penetration,
	float PenetrationVelocity,
	float Restitution,
	float NormalForce)
{
	if (Penetration <= KINDA_SMALL_NUMBER) return 0.0f;
	if (PenetrationVelocity >= 0.0f) return 0.0f;

	float DampingCoeff = (3.0f * (1.0f - Restitution) * FMath::Abs(PenetrationVelocity)) / (4.0f * Penetration);
	return DampingCoeff * NormalForce;
}

FVector UHertzContactSolver::ComputeFrictionForce(
	const FVector& TangentialVelocity,
	float NormalForce,
	float StaticFriction,
	float DynamicFriction,
	float ViscousDamping,
	float& TangentialDeflection,
	float DeltaTime)
{
	float Speed = TangentialVelocity.Size();

	if (NormalForce <= KINDA_SMALL_NUMBER)
	{
		TangentialDeflection = 0.0f;
		return FVector::ZeroVector;
	}

	FVector TangentDir = (Speed > KINDA_SMALL_NUMBER)
		? TangentialVelocity.GetSafeNormal()
		: FVector(1, 0, 0);

	float MaxStaticFriction = StaticFriction * NormalForce;
	float DynamicFrictionForce = DynamicFriction * NormalForce;

	float StaticThreshold = 0.01f;

	if (Speed < StaticThreshold)
	{
		float Stiffness = 1000000.0f;
		TangentialDeflection += Speed * DeltaTime;

		float SpringForce = Stiffness * TangentialDeflection;

		if (FMath::Abs(SpringForce) <= MaxStaticFriction)
		{
			return -TangentDir * SpringForce;
		}
		else
		{
			TangentialDeflection = FMath::Sign(TangentialDeflection) * MaxStaticFriction / Stiffness;
			return -TangentDir * DynamicFrictionForce;
		}
	}
	else
	{
		float FrictionMag = DynamicFrictionForce + ViscousDamping * Speed;
		TangentialDeflection = 0.0f;
		return -TangentDir * FrictionMag;
	}
}

FHertzContactResult UHertzContactSolver::SolveSpherePlaneContact(
	float Penetration,
	float SphereRadius,
	const FVector& Normal,
	const FVector& RelativeVelocity,
	const FHertzContactParams& Params,
	float DeltaTime)
{
	FHertzContactResult Result;
	Result.bIsInContact = Penetration > 0.0f;

	if (!Result.bIsInContact || !FMath::IsFinite(Penetration) || Normal.ContainsNaN() || RelativeVelocity.ContainsNaN())
	{
		return Result;
	}

	float MaxAllowedPenetration = SphereRadius * Params.MaxPenetrationRatio;
	float SoftPenetrationThreshold = SphereRadius * Params.PenetrationSoftnessThreshold;

	float EffectivePen = Penetration;
	if (Penetration > SoftPenetrationThreshold)
	{
		float OverRatio = (Penetration - SoftPenetrationThreshold) / FMath::Max(MaxAllowedPenetration - SoftPenetrationThreshold, KINDA_SMALL_NUMBER);
		float SoftFactor = 1.0f - FMath::Clamp(OverRatio, 0.0f, 0.9f);
		EffectivePen = SoftPenetrationThreshold + (Penetration - SoftPenetrationThreshold) * SoftFactor;
	}
	EffectivePen = FMath::Min(EffectivePen, MaxAllowedPenetration);

	Result.PenetrationDepth = Penetration;
	Result.EffectivePenetration = EffectivePen;
	Result.ContactNormal = Normal.GetSafeNormal();

	float CombinedModulus = ComputeCombinedModulus(
		Params.YoungsModulus1, Params.YoungsModulus2,
		Params.PoissonRatio1, Params.PoissonRatio2);

	float CombinedRadius = SphereRadius;

	float NormalForceMag = ComputeNormalForce(EffectivePen, CombinedModulus, CombinedRadius);
	Result.ContactRadius = ComputeContactRadius(EffectivePen, CombinedRadius);
	Result.MaxContactPressure = ComputeMaxPressure(NormalForceMag, Result.ContactRadius);

	float PenetrationVelocity = -FVector::DotProduct(RelativeVelocity, Result.ContactNormal);

	float AbsImpactVel = FMath::Abs(PenetrationVelocity);
	float DampingMult = 1.0f;
	if (AbsImpactVel > Params.VelocitySoftnessThreshold)
	{
		float OverRatio = (AbsImpactVel - Params.VelocitySoftnessThreshold) / Params.VelocitySoftnessThreshold;
		DampingMult = 1.0f + FMath::Min(OverRatio, Params.HighVelocityDampingBoost - 1.0f);
	}
	Result.DampingMultiplier = DampingMult;

	float DampingForce = ComputeHuntCrossleyDamping(
		EffectivePen, PenetrationVelocity,
		Params.RestitutionCoefficient, NormalForceMag) * DampingMult;

	float TotalNormalForce = NormalForceMag + DampingForce;

	if (!FMath::IsFinite(TotalNormalForce))
	{
		TotalNormalForce = 0.0f;
	}

	if (TotalNormalForce > Params.MaxNormalForce)
	{
		TotalNormalForce = Params.MaxNormalForce;
		Result.bWasForceClamped = true;
	}

	Result.NormalForceMagnitude = TotalNormalForce;
	Result.NormalForce = Result.ContactNormal * TotalNormalForce;

	if (Result.NormalForce.ContainsNaN())
	{
		Result.NormalForce = FVector::ZeroVector;
		Result.NormalForceMagnitude = 0.0f;
	}

	FVector NormalVel = Result.ContactNormal * FVector::DotProduct(RelativeVelocity, Result.ContactNormal);
	FVector TangentialVel = RelativeVelocity - NormalVel;

	static thread_local float TangentialDeflection = 0.0f;
	Result.ShearForce = ComputeFrictionForce(
		TangentialVel, TotalNormalForce,
		Params.StaticFrictionCoeff, Params.DynamicFrictionCoeff,
		Params.ViscousDamping, TangentialDeflection, DeltaTime);

	if (Result.ShearForce.ContainsNaN())
	{
		Result.ShearForce = FVector::ZeroVector;
	}

	Result.ShearForceMagnitude = Result.ShearForce.Size();
	Result.TotalForce = Result.NormalForce + Result.ShearForce;

	if (Result.TotalForce.ContainsNaN())
	{
		Result.TotalForce = FVector::ZeroVector;
	}

	return Result;
}

FHertzContactResult UHertzContactSolver::SolveSphereSphereContact(
	float Penetration,
	float Radius1,
	float Radius2,
	const FVector& Normal,
	const FVector& RelativeVelocity,
	const FHertzContactParams& Params,
	float DeltaTime)
{
	FHertzContactResult Result;
	Result.bIsInContact = Penetration > 0.0f;

	if (!Result.bIsInContact || !FMath::IsFinite(Penetration) || Normal.ContainsNaN() || RelativeVelocity.ContainsNaN())
	{
		return Result;
	}

	float CombinedRadius = ComputeCombinedRadius(Radius1, Radius2);
	float MaxAllowedPenetration = CombinedRadius * Params.MaxPenetrationRatio;
	float SoftPenetrationThreshold = CombinedRadius * Params.PenetrationSoftnessThreshold;

	float EffectivePen = Penetration;
	if (Penetration > SoftPenetrationThreshold)
	{
		float OverRatio = (Penetration - SoftPenetrationThreshold) / FMath::Max(MaxAllowedPenetration - SoftPenetrationThreshold, KINDA_SMALL_NUMBER);
		float SoftFactor = 1.0f - FMath::Clamp(OverRatio, 0.0f, 0.9f);
		EffectivePen = SoftPenetrationThreshold + (Penetration - SoftPenetrationThreshold) * SoftFactor;
	}
	EffectivePen = FMath::Min(EffectivePen, MaxAllowedPenetration);

	Result.PenetrationDepth = Penetration;
	Result.EffectivePenetration = EffectivePen;
	Result.ContactNormal = Normal.GetSafeNormal();

	float CombinedModulus = ComputeCombinedModulus(
		Params.YoungsModulus1, Params.YoungsModulus2,
		Params.PoissonRatio1, Params.PoissonRatio2);

	float NormalForceMag = ComputeNormalForce(EffectivePen, CombinedModulus, CombinedRadius);
	Result.ContactRadius = ComputeContactRadius(EffectivePen, CombinedRadius);
	Result.MaxContactPressure = ComputeMaxPressure(NormalForceMag, Result.ContactRadius);

	float PenetrationVelocity = -FVector::DotProduct(RelativeVelocity, Result.ContactNormal);

	float AbsImpactVel = FMath::Abs(PenetrationVelocity);
	float DampingMult = 1.0f;
	if (AbsImpactVel > Params.VelocitySoftnessThreshold)
	{
		float OverRatio = (AbsImpactVel - Params.VelocitySoftnessThreshold) / Params.VelocitySoftnessThreshold;
		DampingMult = 1.0f + FMath::Min(OverRatio, Params.HighVelocityDampingBoost - 1.0f);
	}
	Result.DampingMultiplier = DampingMult;

	float DampingForce = ComputeHuntCrossleyDamping(
		EffectivePen, PenetrationVelocity,
		Params.RestitutionCoefficient, NormalForceMag) * DampingMult;

	float TotalNormalForce = NormalForceMag + DampingForce;

	if (!FMath::IsFinite(TotalNormalForce))
	{
		TotalNormalForce = 0.0f;
	}

	if (TotalNormalForce > Params.MaxNormalForce)
	{
		TotalNormalForce = Params.MaxNormalForce;
		Result.bWasForceClamped = true;
	}

	Result.NormalForceMagnitude = TotalNormalForce;
	Result.NormalForce = Result.ContactNormal * TotalNormalForce;

	if (Result.NormalForce.ContainsNaN())
	{
		Result.NormalForce = FVector::ZeroVector;
		Result.NormalForceMagnitude = 0.0f;
	}

	FVector NormalVel = Result.ContactNormal * FVector::DotProduct(RelativeVelocity, Result.ContactNormal);
	FVector TangentialVel = RelativeVelocity - NormalVel;

	static thread_local float TangentialDeflection = 0.0f;
	Result.ShearForce = ComputeFrictionForce(
		TangentialVel, TotalNormalForce,
		Params.StaticFrictionCoeff, Params.DynamicFrictionCoeff,
		Params.ViscousDamping, TangentialDeflection, DeltaTime);

	if (Result.ShearForce.ContainsNaN())
	{
		Result.ShearForce = FVector::ZeroVector;
	}

	Result.ShearForceMagnitude = Result.ShearForce.Size();
	Result.TotalForce = Result.NormalForce + Result.ShearForce;

	if (Result.TotalForce.ContainsNaN())
	{
		Result.TotalForce = FVector::ZeroVector;
	}

	return Result;
}

float UHertzContactSolver::SmoothStep(float Edge0, float Edge1, float X)
{
	float T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0f, 1.0f);
	return T * T * (3.0f - 2.0f * T);
}
