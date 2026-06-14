#include "Bucket/BucketComponent.h"
#include "Ore/OreActor.h"
#include "HertzContactSolver.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

UBucketComponent::UBucketComponent()
{
	PrimaryComponentTick.bCanEverTick = true;

	BucketWidth = 350.0f;
	BucketDepth = 400.0f;
	BucketHeight = 250.0f;
	CuttingEdgeAngle = 45.0f;

	NumContactPointsX = 5;
	NumContactPointsY = 3;
	NumContactPointsZ = 4;
	ContactPointRadius = 30.0f;

	YoungsModulus = 2.0e8f;
	PoissonRatio = 0.3f;
	RestitutionCoefficient = 0.2f;

	StaticFrictionCoeff = 0.8f;
	DynamicFrictionCoeff = 0.5f;

	CohesionStrength = 5000.0f;
	AdhesionForcePerArea = 1000.0f;

	ViscousDamping = 500.0f;

	TotalPayloadMass = 0.0f;
	PayloadCenterOfMass = FVector::ZeroVector;

	bDrawContactPoints = true;
	bDrawContactForces = true;
	DebugForceScale = 0.001f;
}

void UBucketComponent::BeginPlay()
{
	Super::BeginPlay();
	InitializeContactPoints();
}

void UBucketComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (bDrawContactPoints)
	{
		UWorld* World = GetWorld();
		if (World)
		{
			FColor ActiveColor = FColor::Red;
			FColor InactiveColor = FColor(100, 100, 100, 100);

			auto DrawPoints = [&](const TArray<FBucketContactPoint>& Points)
			{
				for (const FBucketContactPoint& Point : Points)
				{
					FVector WorldPos = GetComponentTransform().TransformPosition(Point.LocalPosition);
					FColor Color = Point.bIsInContact ? ActiveColor : InactiveColor;
					DrawDebugSphere(World, WorldPos, Point.ContactRadius * 0.5f, 8, Color, false, -1, 0, 0.5f);

					if (bDrawContactForces && Point.bIsInContact)
					{
						FVector ForceEnd = WorldPos + Point.ContactForce * DebugForceScale;
						DrawDebugLine(World, WorldPos, ForceEnd, FColor::Green, false, -1, 0, 1.0f);
					}
				}
			};

			DrawPoints(BottomContactPoints);
			DrawPoints(BackContactPoints);
			DrawPoints(LeftContactPoints);
			DrawPoints(RightContactPoints);
		}
	}
}

void UBucketComponent::InitializeContactPoints()
{
	BottomContactPoints.Empty();
	BackContactPoints.Empty();
	LeftContactPoints.Empty();
	RightContactPoints.Empty();

	GenerateBottomContactPoints();
	GenerateBackContactPoints();
	GenerateSideContactPoints();
}

void UBucketComponent::GenerateBottomContactPoints()
{
	float HalfWidth = BucketWidth * 0.5f;
	float HalfDepth = BucketDepth * 0.5f;
	float BottomZ = 0.0f;

	for (int32 ix = 0; ix < NumContactPointsX; ix++)
	{
		float T = (float)ix / (float)FMath::Max(1, NumContactPointsX - 1);
		float X = FMath::Lerp(-HalfDepth, HalfDepth, T);

		for (int32 iy = 0; iy < NumContactPointsY; iy++)
		{
			float S = (float)iy / (float)FMath::Max(1, NumContactPointsY - 1);
			float Y = FMath::Lerp(-HalfWidth, HalfWidth, S);

			FBucketContactPoint Point;
			Point.LocalPosition = FVector(X, Y, BottomZ);
			Point.LocalNormal = FVector(0, 0, 1);
			Point.ContactRadius = ContactPointRadius;
			Point.HertzModulus = YoungsModulus;
			Point.PoissonRatio = PoissonRatio;

			BottomContactPoints.Add(Point);
		}
	}
}

void UBucketComponent::GenerateBackContactPoints()
{
	float HalfWidth = BucketWidth * 0.5f;
	float BackX = -BucketDepth * 0.5f;

	for (int32 iz = 0; iz < NumContactPointsZ; iz++)
	{
		float T = (float)iz / (float)FMath::Max(1, NumContactPointsZ - 1);
		float Z = FMath::Lerp(0.0f, BucketHeight, T);

		for (int32 iy = 0; iy < NumContactPointsY; iy++)
		{
			float S = (float)iy / (float)FMath::Max(1, NumContactPointsY - 1);
			float Y = FMath::Lerp(-HalfWidth, HalfWidth, S);

			FBucketContactPoint Point;
			Point.LocalPosition = FVector(BackX, Y, Z);
			Point.LocalNormal = FVector(1, 0, 0);
			Point.ContactRadius = ContactPointRadius;
			Point.HertzModulus = YoungsModulus;
			Point.PoissonRatio = PoissonRatio;

			BackContactPoints.Add(Point);
		}
	}
}

void UBucketComponent::GenerateSideContactPoints()
{
	float HalfDepth = BucketDepth * 0.5f;
	float HalfWidth = BucketWidth * 0.5f;

	for (int32 ix = 0; ix < NumContactPointsX; ix++)
	{
		float T = (float)ix / (float)FMath::Max(1, NumContactPointsX - 1);
		float X = FMath::Lerp(-HalfDepth, HalfDepth, T);

		for (int32 iz = 0; iz < NumContactPointsZ; iz++)
		{
			float S = (float)iz / (float)FMath::Max(1, NumContactPointsZ - 1);
			float Z = FMath::Lerp(0.0f, BucketHeight, S);

			FBucketContactPoint PointLeft;
			PointLeft.LocalPosition = FVector(X, -HalfWidth, Z);
			PointLeft.LocalNormal = FVector(0, 1, 0);
			PointLeft.ContactRadius = ContactPointRadius;
			PointLeft.HertzModulus = YoungsModulus;
			PointLeft.PoissonRatio = PoissonRatio;
			LeftContactPoints.Add(PointLeft);

			FBucketContactPoint PointRight;
			PointRight.LocalPosition = FVector(X, HalfWidth, Z);
			PointRight.LocalNormal = FVector(0, -1, 0);
			PointRight.ContactRadius = ContactPointRadius;
			PointRight.HertzModulus = YoungsModulus;
			PointRight.PoissonRatio = PoissonRatio;
			RightContactPoints.Add(PointRight);
		}
	}
}

void UBucketComponent::UpdateContacts(const TArray<AOreActor*>& Ores, float DeltaTime)
{
	TotalPayloadMass = 0.0f;

	auto UpdatePointArray = [&](TArray<FBucketContactPoint>& Points)
	{
		for (FBucketContactPoint& Point : Points)
		{
			UpdateContactPoint(Point, Ores, DeltaTime);
		}
	};

	UpdatePointArray(BottomContactPoints);
	UpdatePointArray(BackContactPoints);
	UpdatePointArray(LeftContactPoints);
	UpdatePointArray(RightContactPoints);

	UpdatePayloadMass();
	UpdatePayloadCOM();
}

void UBucketComponent::UpdateContactPoint(FBucketContactPoint& Point, const TArray<AOreActor*>& Ores, float DeltaTime)
{
	Point.bIsInContact = false;
	Point.PenetrationDepth = 0.0f;
	Point.ContactForce = FVector::ZeroVector;
	Point.NormalForce = FVector::ZeroVector;
	Point.ShearForce = FVector::ZeroVector;
	Point.ContactedOre = nullptr;

	FVector WorldPos = GetComponentTransform().TransformPosition(Point.LocalPosition);
	FVector WorldNormal = GetComponentTransform().TransformVectorNoScale(Point.LocalNormal);

	float MaxPenetration = 0.0f;
	AOreActor* ClosestOre = nullptr;

	for (AOreActor* Ore : Ores)
	{
		if (!Ore) continue;

		float Penetration = 0.0f;
		FVector Normal = FVector::ZeroVector;

		if (CheckOreContact(Point, Ore, Penetration, Normal))
		{
			if (Penetration > MaxPenetration)
			{
				MaxPenetration = Penetration;
				ClosestOre = Ore;
			}
		}
	}

	if (ClosestOre && MaxPenetration > 0.0f)
	{
		Point.bIsInContact = true;
		Point.PenetrationDepth = MaxPenetration;
		Point.ContactedOre = ClosestOre;

		FHertzContactParams Params;
		Params.YoungsModulus1 = YoungsModulus;
		Params.YoungsModulus2 = ClosestOre->YoungsModulus;
		Params.PoissonRatio1 = PoissonRatio;
		Params.PoissonRatio2 = ClosestOre->PoissonRatio;
		Params.StaticFrictionCoeff = StaticFrictionCoeff;
		Params.DynamicFrictionCoeff = DynamicFrictionCoeff;
		Params.RestitutionCoefficient = RestitutionCoefficient;
		Params.ViscousDamping = ViscousDamping;
		Params.Radius1 = Point.ContactRadius;
		Params.Radius2 = ClosestOre->GetOreRadius();

		FVector RelVelocity = ClosestOre->GetVelocity() - GetComponentVelocity();

		FHertzContactResult Result = UHertzContactSolver::SolveSpherePlaneContact(
			MaxPenetration,
			Point.ContactRadius,
			WorldNormal,
			RelVelocity,
			Params,
			DeltaTime
		);

		Point.ContactForce = Result.TotalForce;
		Point.NormalForce = Result.NormalForce;
		Point.ShearForce = Result.ShearForce;

		ClosestOre->AddContactForce(-Result.TotalForce, WorldPos);
	}
}

bool UBucketComponent::CheckOreContact(const FBucketContactPoint& Point, AOreActor* Ore, float& OutPenetration, FVector& OutNormal) const
{
	if (!Ore) return false;

	FVector WorldPos = GetComponentTransform().TransformPosition(Point.LocalPosition);
	FVector WorldNormal = GetComponentTransform().TransformVectorNoScale(Point.LocalNormal);

	FVector OrePos = Ore->GetActorLocation();
	float OreRadius = Ore->GetOreRadius();

	FVector ToOre = OrePos - WorldPos;
	float DistAlongNormal = FVector::DotProduct(ToOre, WorldNormal);

	if (DistAlongNormal > OreRadius + Point.ContactRadius)
	{
		return false;
	}

	FVector PerpDist = ToOre - WorldNormal * DistAlongNormal;
	float PerpDistMag = PerpDist.Size();

	if (PerpDistMag > Point.ContactRadius + OreRadius * 0.5f)
	{
		return false;
	}

	float Penetration = OreRadius - DistAlongNormal;
	if (Penetration > 0.0f)
	{
		OutPenetration = Penetration;
		OutNormal = -WorldNormal;
		return true;
	}

	return false;
}

FVector UBucketComponent::ComputeHertzNormalForce(float Penetration, float Radius, float CombinedModulus) const
{
	return FVector::ZeroVector;
}

FVector UBucketComponent::ComputeHertzShearForce(const FVector& TangentialVelocity, float NormalForceMagnitude, float DeltaTime) const
{
	return FVector::ZeroVector;
}

float UBucketComponent::ComputeTotalPayloadMass() const
{
	float TotalMass = 0.0f;
	for (const TWeakObjectPtr<AOreActor>& OrePtr : CapturedOres)
	{
		if (OrePtr.IsValid())
		{
			TotalMass += OrePtr->GetOreMass();
		}
	}
	return TotalMass;
}

FVector UBucketComponent::GetTotalContactForce() const
{
	FVector TotalForce = FVector::ZeroVector;

	auto SumForces = [&](const TArray<FBucketContactPoint>& Points)
	{
		for (const FBucketContactPoint& P : Points)
		{
			if (P.bIsInContact)
			{
				TotalForce += P.ContactForce;
			}
		}
	};

	SumForces(BottomContactPoints);
	SumForces(BackContactPoints);
	SumForces(LeftContactPoints);
	SumForces(RightContactPoints);

	return TotalForce;
}

FVector UBucketComponent::GetTotalContactTorque() const
{
	FVector TotalTorque = FVector::ZeroVector;
	FVector BucketPos = GetComponentLocation();

	auto SumTorques = [&](const TArray<FBucketContactPoint>& Points)
	{
		for (const FBucketContactPoint& P : Points)
		{
			if (P.bIsInContact)
			{
				FVector WorldPos = GetComponentTransform().TransformPosition(P.LocalPosition);
				FVector Radius = WorldPos - BucketPos;
				TotalTorque += FVector::CrossProduct(Radius, P.ContactForce);
			}
		}
	};

	SumTorques(BottomContactPoints);
	SumTorques(BackContactPoints);
	SumTorques(LeftContactPoints);
	SumTorques(RightContactPoints);

	return TotalTorque;
}

int32 UBucketComponent::GetNumActiveContacts() const
{
	int32 Count = 0;

	auto CountActive = [&](const TArray<FBucketContactPoint>& Points)
	{
		for (const FBucketContactPoint& P : Points)
		{
			if (P.bIsInContact) Count++;
		}
	};

	CountActive(BottomContactPoints);
	CountActive(BackContactPoints);
	CountActive(LeftContactPoints);
	CountActive(RightContactPoints);

	return Count;
}

void UBucketComponent::AddPayload(AOreActor* Ore)
{
	if (!Ore) return;

	for (const TWeakObjectPtr<AOreActor>& OrePtr : CapturedOres)
	{
		if (OrePtr.Get() == Ore) return;
	}

	CapturedOres.Add(Ore);
	UpdatePayloadMass();
}

void UBucketComponent::RemovePayload(AOreActor* Ore)
{
	if (!Ore) return;

	for (int32 i = CapturedOres.Num() - 1; i >= 0; i--)
	{
		if (CapturedOres[i].Get() == Ore)
		{
			CapturedOres.RemoveAt(i);
			break;
		}
	}
	UpdatePayloadMass();
}

bool UBucketComponent::IsOreInsideBucket(AOreActor* Ore) const
{
	if (!Ore) return false;

	FVector LocalPos = GetComponentTransform().InverseTransformPosition(Ore->GetActorLocation());
	float OreRadius = Ore->GetOreRadius();

	float HalfWidth = BucketWidth * 0.5f;
	float HalfDepth = BucketDepth * 0.5f;

	return (LocalPos.X >= -HalfDepth - OreRadius && LocalPos.X <= HalfDepth + OreRadius &&
			LocalPos.Y >= -HalfWidth - OreRadius && LocalPos.Y <= HalfWidth + OreRadius &&
			LocalPos.Z >= -OreRadius && LocalPos.Z <= BucketHeight + OreRadius);
}

FTransform UBucketComponent::GetBulkMaterialTransform() const
{
	return FTransform(GetComponentQuat(), GetComponentLocation() + PayloadCenterOfMass);
}

void UBucketComponent::UpdatePayloadMass()
{
	TotalPayloadMass = 0.0f;
	for (const TWeakObjectPtr<AOreActor>& OrePtr : CapturedOres)
	{
		if (OrePtr.IsValid())
		{
			TotalPayloadMass += OrePtr->GetOreMass();
		}
	}
}

void UBucketComponent::UpdatePayloadCOM()
{
	if (CapturedOres.Num() == 0)
	{
		PayloadCenterOfMass = FVector::ZeroVector;
		return;
	}

	FVector SumPos = FVector::ZeroVector;
	float TotalMass = 0.0f;

	for (const TWeakObjectPtr<AOreActor>& OrePtr : CapturedOres)
	{
		if (OrePtr.IsValid())
		{
			float Mass = OrePtr->GetOreMass();
			FVector LocalPos = GetComponentTransform().InverseTransformPosition(OrePtr->GetActorLocation());
			SumPos += LocalPos * Mass;
			TotalMass += Mass;
		}
	}

	if (TotalMass > KINDA_SMALL_NUMBER)
	{
		PayloadCenterOfMass = SumPos / TotalMass;
	}
}
