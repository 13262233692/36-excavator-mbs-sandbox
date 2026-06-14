#include "MBS/CollisionZone.h"
#include "DrawDebugHelpers.h"

FTransform FCollisionZone::GetWorldTransform() const
{
	return FTransform(WorldRotation.Quaternion(), WorldPosition, FVector(1.0f));
}

bool FCollisionZone::IsPointInsideBox(const FVector& LocalPoint) const
{
	return FMath::Abs(LocalPoint.X) <= BoxExtent.X &&
		   FMath::Abs(LocalPoint.Y) <= BoxExtent.Y &&
		   FMath::Abs(LocalPoint.Z) <= BoxExtent.Z;
}

bool FCollisionZone::IsPointInsideSphere(const FVector& LocalPoint) const
{
	return LocalPoint.SizeSquared() <= SphereRadius * SphereRadius;
}

bool FCollisionZone::IsPointInsideCylinder(const FVector& LocalPoint) const
{
	float RadiusSq = LocalPoint.X * LocalPoint.X + LocalPoint.Y * LocalPoint.Y;
	return RadiusSq <= CylinderRadius * CylinderRadius &&
		   FMath::Abs(LocalPoint.Z) <= CylinderHeight * 0.5f;
}

float FCollisionZone::DistanceToBox(const FVector& LocalPoint) const
{
	FVector Closest(
		FMath::Clamp(LocalPoint.X, -BoxExtent.X, BoxExtent.X),
		FMath::Clamp(LocalPoint.Y, -BoxExtent.Y, BoxExtent.Y),
		FMath::Clamp(LocalPoint.Z, -BoxExtent.Z, BoxExtent.Z)
	);

	FVector Diff = LocalPoint - Closest;

	return Diff.Size();
}

float FCollisionZone::DistanceToSphere(const FVector& LocalPoint) const
{
	float Dist = LocalPoint.Size() - SphereRadius;
	return FMath::Max(Dist, 0.0f);
}

float FCollisionZone::DistanceToCylinder(const FVector& LocalPoint) const
{
	float RadialDist = FMath::Sqrt(LocalPoint.X * LocalPoint.X + LocalPoint.Y * LocalPoint.Y) - CylinderRadius;
	RadialDist = FMath::Max(RadialDist, 0.0f);

	float AxialDist = FMath::Abs(LocalPoint.Z) - CylinderHeight * 0.5f;
	AxialDist = FMath::Max(AxialDist, 0.0f);

	return FMath::Sqrt(RadialDist * RadialDist + AxialDist * AxialDist);
}

bool FCollisionZone::IsPointInsideZone(const FVector& WorldPoint) const
{
	if (!bIsEnabled) return false;

	FTransform WorldTrans = GetWorldTransform();
	FVector LocalPoint = WorldTrans.InverseTransformPosition(WorldPoint);

	switch (ZoneType)
	{
	case ECollisionZoneType::Box:
		return IsPointInsideBox(LocalPoint);
	case ECollisionZoneType::Sphere:
		return IsPointInsideSphere(LocalPoint);
	case ECollisionZoneType::Cylinder:
		return IsPointInsideCylinder(LocalPoint);
	default:
		return false;
	}
}

float FCollisionZone::DistanceToZone(const FVector& WorldPoint) const
{
	if (!bIsEnabled) return FLT_MAX;

	FTransform WorldTrans = GetWorldTransform();
	FVector LocalPoint = WorldTrans.InverseTransformPosition(WorldPoint);

	float Dist = 0.0f;

	switch (ZoneType)
	{
	case ECollisionZoneType::Box:
		Dist = DistanceToBox(LocalPoint);
		break;
	case ECollisionZoneType::Sphere:
		Dist = DistanceToSphere(LocalPoint);
		break;
	case ECollisionZoneType::Cylinder:
		Dist = DistanceToCylinder(LocalPoint);
		break;
	default:
		Dist = FLT_MAX;
		break;
	}

	return Dist;
}

FVector FCollisionZone::GetClosestPointOnZone(const FVector& WorldPoint) const
{
	if (!bIsEnabled) return WorldPoint;

	FTransform WorldTrans = GetWorldTransform();
	FVector LocalPoint = WorldTrans.InverseTransformPosition(WorldPoint);
	FVector LocalClosest;

	switch (ZoneType)
	{
	case ECollisionZoneType::Box:
		LocalClosest = FVector(
			FMath::Clamp(LocalPoint.X, -BoxExtent.X, BoxExtent.X),
			FMath::Clamp(LocalPoint.Y, -BoxExtent.Y, BoxExtent.Y),
			FMath::Clamp(LocalPoint.Z, -BoxExtent.Z, BoxExtent.Z)
		);
		break;
	case ECollisionZoneType::Sphere:
		if (LocalPoint.SizeSquared() > KINDA_SMALL_NUMBER)
		{
			LocalClosest = LocalPoint.GetSafeNormal() * SphereRadius;
		}
		else
		{
			LocalClosest = FVector(SphereRadius, 0, 0);
		}
		break;
	case ECollisionZoneType::Cylinder:
	{
		float Radial = FMath::Sqrt(LocalPoint.X * LocalPoint.X + LocalPoint.Y * LocalPoint.Y);
		if (Radial > KINDA_SMALL_NUMBER)
		{
			LocalClosest.X = (LocalPoint.X / Radial) * CylinderRadius;
			LocalClosest.Y = (LocalPoint.Y / Radial) * CylinderRadius;
		}
		else
		{
			LocalClosest.X = CylinderRadius;
			LocalClosest.Y = 0;
		}
		LocalClosest.Z = FMath::Clamp(LocalPoint.Z, -CylinderHeight * 0.5f, CylinderHeight * 0.5f);
	}
		break;
	default:
		LocalClosest = LocalPoint;
		break;
	}

	return WorldTrans.TransformPosition(LocalClosest);
}

ECollisionWarningLevel FCollisionZone::GetWarningLevel(const FVector& WorldPoint, const FVector& Velocity) const
{
	if (!bIsEnabled) return ECollisionWarningLevel::Normal;

	float Distance = DistanceToZone(WorldPoint);
	float ApproachSpeed = 0.0f;

	FVector ToZone = GetClosestPointOnZone(WorldPoint) - WorldPoint;
	if (ToZone.Normalize();
	if (Velocity.SizeSquared() > KINDA_SMALL_NUMBER)
	{
		FVector VelDir = Velocity.GetSafeNormal();
		ApproachSpeed = FVector::DotProduct(VelDir, ToZone) * Velocity.Size();
	}

	if (Distance < 0.0f)
	{
		return ECollisionWarningLevel::Imminent;
	}

	float TimeToContact = (ApproachSpeed > KINDA_SMALL_NUMBER) ? (Distance / ApproachSpeed) : FLT_MAX;

	if (TimeToContact < 0.1f && ApproachSpeed > 500.0f)
	{
		return ECollisionWarningLevel::Imminent;
	}
	else if (TimeToContact < 0.3f)
	{
		return ECollisionWarningLevel::Critical;
	}
	else if (Distance < CriticalRadius || TimeToContact < 1.0f)
	{
		return ECollisionWarningLevel::Warning;
	}
	else if (Distance < WarningRadius || TimeToContact < 2.0f)
	{
		return ECollisionWarningLevel::Advisory;
	}

	return ECollisionWarningLevel::Normal;
}

void FCollisionZone::DrawDebugZone(UWorld* World, float Duration) const
{
	if (!World || !bIsEnabled) return;

	FTransform Trans = GetWorldTransform();

	switch (ZoneType)
	{
	case ECollisionZoneType::Box:
		DrawDebugBox(World, Trans.GetLocation(), BoxExtent, Trans.GetRotation(), DebugColor, false, Duration, 0, 2.0f);
		break;
	case ECollisionZoneType::Sphere:
		DrawDebugSphere(World, Trans.GetLocation(), SphereRadius, 32, DebugColor, false, Duration, 0, 2.0f);
		break;
	case ECollisionZoneType::Cylinder:
		DrawDebugSphere(World, Trans.GetLocation(), CylinderRadius, 32, DebugColor, false, Duration, 0, 2.0f);
		break;
	}
}

FCollisionZone UCollisionZoneLibrary::CreateBoxZone(FName Name, FVector Position, FVector Extent, float WarningRadius)
{
	FCollisionZone Zone;
	Zone.ZoneName = Name;
	Zone.ZoneType = ECollisionZoneType::Box;
	Zone.WorldPosition = Position;
	Zone.BoxExtent = Extent;
	Zone.WarningRadius = WarningRadius;
	Zone.CriticalRadius = WarningRadius * 0.5f;
	Zone.DebugColor = FColor::Red;
	return Zone;
}

FCollisionZone UCollisionZoneLibrary::CreateSphereZone(FName Name, FVector Position, float Radius, float WarningRadius)
{
	FCollisionZone Zone;
	Zone.ZoneName = Name;
	Zone.ZoneType = ECollisionZoneType::Sphere;
	Zone.WorldPosition = Position;
	Zone.SphereRadius = Radius;
	Zone.WarningRadius = WarningRadius;
	Zone.CriticalRadius = WarningRadius * 0.5f;
	Zone.DebugColor = FColor::Red;
	return Zone;
}

FCollisionZone UCollisionZoneLibrary::CreateCylinderZone(FName Name, FVector Position, float Radius, float Height, float WarningRadius)
{
	FCollisionZone Zone;
	Zone.ZoneName = Name;
	Zone.ZoneType = ECollisionZoneType::Cylinder;
	Zone.WorldPosition = Position;
	Zone.CylinderRadius = Radius;
	Zone.CylinderHeight = Height;
	Zone.WarningRadius = WarningRadius;
	Zone.CriticalRadius = WarningRadius * 0.5f;
	Zone.DebugColor = FColor::Red;
	return Zone;
}

ECollisionWarningLevel UCollisionZoneLibrary::GetHighestWarningLevel(const TArray<FCollisionZone>& Zones, const FVector& Point, const FVector& Velocity)
{
	ECollisionWarningLevel Highest = ECollisionWarningLevel::Normal;

	for (const FCollisionZone& Zone : Zones)
	{
		ECollisionWarningLevel Level = Zone.GetWarningLevel(Point, Velocity);
		if (Level > Highest)
		{
			Highest = Level;
		}
	}

	return Highest;
}

float UCollisionZoneLibrary::GetMinimumDistanceToAnyZone(const TArray<FCollisionZone>& Zones, const FVector& Point)
{
	float MinDist = FLT_MAX;

	for (const FCollisionZone& Zone : Zones)
	{
		float Dist = Zone.DistanceToZone(Point);
		if (Dist < MinDist)
		{
			MinDist = Dist;
		}
	}

	return MinDist;
}
