#include "Ore/OrePileManager.h"
#include "Ore/OreActor.h"
#include "Math/RandomStream.h"

AOrePileManager::AOrePileManager()
{
	PrimaryActorTick.bCanEverTick = false;

	NumOres = 100;
	PileRadius = 2000.0f;
	PileHeight = 1000.0f;
	PileShape = EOrePileShape::Cone;

	MinOreRadius = 30.0f;
	MaxOreRadius = 150.0f;
	SizeDistribution = 0.5f;

	DefaultOreType = EOreType::Boulder;
	Density = 3000.0f;

	bSimulatePhysics = true;
	GroundHeight = 0.0f;
}

void AOrePileManager::BeginPlay()
{
	Super::BeginPlay();
	GenerateOrePile();
}

void AOrePileManager::GenerateOrePile()
{
	ClearOrePile();

	FRandomStream RandomStream(12345);

	for (int32 i = 0; i < NumOres; i++)
	{
		FVector Location = GeneratePilePosition(i);
		float Radius = GenerateOreSize(i);

		AOreActor* Ore = SpawnOre(Location + GetActorLocation(), Radius);
		if (Ore)
		{
			Ore->OreType = DefaultOreType;
			Ore->Density = Density;
			Ore->Gravity = FVector(0, 0, -981.0f);

			float Volume = (4.0f / 3.0f) * PI * FMath::Pow(Radius, 3.0f);
			Ore->OreMass = Density * Volume * 0.000001f;

			Ore->InitializeOre();
		}
	}
}

void AOrePileManager::ClearOrePile()
{
	for (AOreActor* Ore : OreActors)
	{
		if (Ore && Ore->IsValidLowLevel())
		{
			Ore->Destroy();
		}
	}
	OreActors.Empty();
}

void AOrePileManager::ResetPile()
{
	GenerateOrePile();
}

AOreActor* AOrePileManager::SpawnOre(const FVector& Location, float Radius)
{
	UClass* OreClassToUse = OreClass ? *OreClass : AOreActor::StaticClass();

	FActorSpawnParameters Params;
	Params.Owner = this;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AdjustIfPossibleButAlwaysSpawn;

	AOreActor* Ore = GetWorld()->SpawnActor<AOreActor>(OreClassToUse, Location, FRotator::ZeroRotator, Params);

	if (Ore)
	{
		Ore->OreRadius = Radius;
		OreActors.Add(Ore);
	}

	return Ore;
}

float AOrePileManager::GetTotalPileMass() const
{
	float TotalMass = 0.0f;
	for (const AOreActor* Ore : OreActors)
	{
		if (Ore)
		{
			TotalMass += Ore->GetOreMass();
		}
	}
	return TotalMass;
}

TArray<AOreActor*> AOrePileManager::GetOresInRadius(const FVector& Center, float Radius) const
{
	TArray<AOreActor*> Result;
	float RadiusSq = Radius * Radius;

	for (AOreActor* Ore : OreActors)
	{
		if (Ore)
		{
			FVector Dist = Ore->GetActorLocation() - Center;
			if (Dist.SizeSquared2D() <= RadiusSq)
			{
				Result.Add(Ore);
			}
		}
	}

	return Result;
}

TArray<AOreActor*> AOrePileManager::GetOresInVolume(const FVector& Min, const FVector& Max) const
{
	TArray<AOreActor*> Result;

	for (AOreActor* Ore : OreActors)
	{
		if (!Ore) continue;

		FVector Pos = Ore->GetActorLocation();
		float R = Ore->GetOreRadius();

		if (Pos.X + R >= Min.X && Pos.X - R <= Max.X &&
			Pos.Y + R >= Min.Y && Pos.Y - R <= Max.Y &&
			Pos.Z + R >= Min.Z && Pos.Z - R <= Max.Z)
		{
			Result.Add(Ore);
		}
	}

	return Result;
}

FVector AOrePileManager::GeneratePilePosition(int32 Index) const
{
	FRandomStream RandomStream(Index * 7 + 1337);
	FVector Result = FVector::ZeroVector;

	switch (PileShape)
	{
	case EOrePileShape::Cone:
	{
		float Angle = RandomStream.FRand() * 2.0f * PI;
		float RadialFactor = FMath::Sqrt(RandomStream.FRand());
		float R = RadialFactor * PileRadius;
		float HeightFactor = 1.0f - RadialFactor;
		float Height = RandomStream.FRand() * HeightFactor * PileHeight + GroundHeight;

		Result.X = FMath::Cos(Angle) * R;
		Result.Y = FMath::Sin(Angle) * R;
		Result.Z = Height + MaxOreRadius;
		break;
	}
	case EOrePileShape::Flat:
	{
		float Angle = RandomStream.FRand() * 2.0f * PI;
		float R = FMath::Sqrt(RandomStream.FRand()) * PileRadius * 0.8f;
		float Height = RandomStream.FRand() * MinOreRadius * 3.0f + GroundHeight;

		Result.X = FMath::Cos(Angle) * R;
		Result.Y = FMath::Sin(Angle) * R;
		Result.Z = Height + MaxOreRadius;
		break;
	}
	case EOrePileShape::Random:
	default:
	{
		float Angle = RandomStream.FRand() * 2.0f * PI;
		float R = RandomStream.FRand() * PileRadius;
		float Height = RandomStream.FRand() * PileHeight + GroundHeight;

		Result.X = FMath::Cos(Angle) * R;
		Result.Y = FMath::Sin(Angle) * R;
		Result.Z = Height + MaxOreRadius;
		break;
	}
	}

	return Result;
}

float AOrePileManager::GenerateOreSize(int32 Index) const
{
	FRandomStream RandomStream(Index * 13 + 42);

	float T = RandomStream.FRand();
	T = FMath::Pow(T, 1.0f / (1.0f + SizeDistribution));

	float Radius = FMath::Lerp(MinOreRadius, MaxOreRadius, T);
	return Radius;
}
