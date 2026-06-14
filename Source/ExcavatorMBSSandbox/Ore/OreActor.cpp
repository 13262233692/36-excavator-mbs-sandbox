#include "Ore/OreActor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "DrawDebugHelpers.h"
#include "Materials/MaterialInstanceDynamic.h"

AOreActor::AOreActor()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;

	OreMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("OreMesh"));
	RootComponent = OreMesh;
	OreMesh->SetCollisionProfileName(TEXT("BlockAll"));
	OreMesh->SetSimulatePhysics(false);

	OreType = EOreType::Boulder;
	OreRadius = 100.0f;
	OreMass = 5000.0f;
	Density = 3000.0f;

	YoungsModulus = 1.0e8f;
	PoissonRatio = 0.25f;
	Restitution = 0.3f;
	StaticFriction = 0.8f;
	DynamicFriction = 0.5f;

	LinearVelocity = FVector::ZeroVector;
	AngularVelocity = FVector::ZeroVector;
	LinearAcceleration = FVector::ZeroVector;
	AngularAcceleration = FVector::ZeroVector;

	bIsGrounded = false;
	bIsInBucket = false;
	bIsAttached = false;

	AttractionStrength = 5000.0f;
	AttachmentThreshold = 10.0f;

	TotalForce = FVector::ZeroVector;
	TotalTorque = FVector::ZeroVector;

	LinearDamping = 0.1f;
	AngularDamping = 0.2f;
	Gravity = FVector(0, 0, -981.0f);

	bDrawDebug = false;
}

void AOreActor::BeginPlay()
{
	Super::BeginPlay();
	InitializeOre();
}

void AOreActor::InitializeOre()
{
	ComputeInertiaTensor();

	if (OreMass <= KINDA_SMALL_NUMBER && OreRadius > KINDA_SMALL_NUMBER)
	{
		float Volume = (4.0f / 3.0f) * PI * FMath::Pow(OreRadius, 3.0f);
		OreMass = Density * Volume * 0.001f;
	}

	if (OreRadius <= KINDA_SMALL_NUMBER && OreMass > KINDA_SMALL_NUMBER)
	{
		float Volume = OreMass / Density * 1000.0f;
		OreRadius = FMath::Pow((3.0f * Volume) / (4.0f * PI), 1.0f / 3.0f);
	}

	if (OreMesh)
	{
		FVector Scale = FVector(OreRadius / 50.0f);
		OreMesh->SetWorldScale3D(Scale);
	}
}

void AOreActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (!bIsAttached)
	{
		UpdatePhysics(DeltaTime);
	}
	else if (AttachedBucket.IsValid())
	{
		FVector NewPos = AttachedBucket->GetComponentTransform().TransformPosition(RelativeAttachPosition);
		FQuat NewRot = AttachedBucket->GetComponentTransform().GetRotation() * RelativeAttachRotation;
		SetActorLocationAndRotation(NewPos, NewRot);
	}

	UpdateContacts(DeltaTime);

	if (bDrawDebug)
	{
		UWorld* World = GetWorld();
		if (World)
		{
			DrawDebugSphere(World, GetActorLocation(), OreRadius, 16,
				bIsAttached ? FColor::Green : (bIsGrounded ? FColor::Yellow : FColor::White),
				false, -1, 0, 1.0f);
		}
	}
}

void AOreActor::AddContactForce(const FVector& Force, const FVector& Position)
{
	TotalForce += Force;

	FVector Radius = Position - GetActorLocation();
	TotalTorque += FVector::CrossProduct(Radius, Force);

	FOreContactInfo Contact;
	Contact.ContactPosition = Position;
	Contact.ContactForce = Force;
	Contact.ContactDepth = Force.Size() / YoungsModulus;
	Contact.ContactAge = 0.0f;
	Contacts.Add(Contact);
}

void AOreActor::ApplyForce(const FVector& Force)
{
	TotalForce += Force;
}

void AOreActor::ApplyTorque(const FVector& Torque)
{
	TotalTorque += Torque;
}

void AOreActor::UpdatePhysics(float DeltaTime)
{
	TotalForce += Gravity * OreMass;

	IntegrateSemiImplicitEuler(DeltaTime);

	bIsGrounded = CheckGroundCollision(0.0f);
	if (bIsGrounded)
	{
		ResolveGroundCollision(0.0f);
	}

	TotalForce = FVector::ZeroVector;
	TotalTorque = FVector::ZeroVector;
}

void AOreActor::IntegrateSemiImplicitEuler(float DeltaTime)
{
	LinearAcceleration = TotalForce / OreMass;

	FVector LinearDampingForce = -LinearVelocity * LinearDamping * OreMass;
	LinearAcceleration += LinearDampingForce / OreMass;

	LinearVelocity += LinearAcceleration * DeltaTime;

	FVector NewPos = GetActorLocation() + LinearVelocity * DeltaTime;
	SetActorLocation(NewPos);

	FVector AngularDampingTorque = -AngularVelocity * AngularDamping;

	FVector Inertia = GetInertiaTensorDiagonal();
	AngularAcceleration = FVector(
		TotalTorque.X / Inertia.X,
		TotalTorque.Y / Inertia.Y,
		TotalTorque.Z / Inertia.Z
	);
	AngularAcceleration += AngularDampingTorque.ComponentDiv(Inertia);

	AngularVelocity += AngularAcceleration * DeltaTime;

	FQuat CurrentRot = GetActorQuat();
	FQuat DeltaRot = FQuat(AngularVelocity * 0.5f, 0.0f) * CurrentRot * DeltaTime;
	FQuat NewRot = CurrentRot + DeltaRot;
	NewRot.Normalize();
	SetActorRotation(NewRot);
}

FVector AOreActor::GetInertiaTensorDiagonal() const
{
	return InertiaTensorDiagonal;
}

void AOreActor::ComputeInertiaTensor()
{
	float I = (2.0f / 5.0f) * OreMass * OreRadius * OreRadius;
	InertiaTensorDiagonal = FVector(I, I, I);
}

float AOreActor::GetKineticEnergy() const
{
	float LinearKE = 0.5f * OreMass * LinearVelocity.SizeSquared();
	FVector Inertia = GetInertiaTensorDiagonal();
	float AngularKE = 0.5f * (Inertia.X * AngularVelocity.X * AngularVelocity.X +
							  Inertia.Y * AngularVelocity.Y * AngularVelocity.Y +
							  Inertia.Z * AngularVelocity.Z * AngularVelocity.Z);
	return LinearKE + AngularKE;
}

float AOreActor::GetPotentialEnergy(float GroundHeight) const
{
	float Height = GetActorLocation().Z - GroundHeight;
	return OreMass * 981.0f * Height;
}

bool AOreActor::CheckGroundCollision(float GroundHeight)
{
	float BottomZ = GetActorLocation().Z - OreRadius;
	return BottomZ <= GroundHeight + KINDA_SMALL_NUMBER;
}

void AOreActor::ResolveGroundCollision(float GroundHeight)
{
	float Penetration = GroundHeight - (GetActorLocation().Z - OreRadius);
	if (Penetration <= 0.0f) return;

	FVector NewPos = GetActorLocation();
	NewPos.Z = GroundHeight + OreRadius;
	SetActorLocation(NewPos);

	if (LinearVelocity.Z < 0.0f)
	{
		float ImpactVelocity = -LinearVelocity.Z;
		float RestitutionFactor = 1.0f + Restitution;
		LinearVelocity.Z += ImpactVelocity * RestitutionFactor;

		float FrictionImpulse = ImpactVelocity * Restitution * (StaticFriction + DynamicFriction) * 0.5f;

		if (FMath::Abs(LinearVelocity.X) < FrictionImpulse / OreMass)
			LinearVelocity.X = 0.0f;
		else
			LinearVelocity.X -= FMath::Sign(LinearVelocity.X) * FrictionImpulse / OreMass;

		if (FMath::Abs(LinearVelocity.Y) < FrictionImpulse / OreMass)
			LinearVelocity.Y = 0.0f;
		else
			LinearVelocity.Y -= FMath::Sign(LinearVelocity.Y) * FrictionImpulse / OreMass;
	}

	bIsGrounded = true;
}

void AOreActor::AttachToBucket(USceneComponent* BucketComponent)
{
	if (!BucketComponent) return;

	AttachedBucket = BucketComponent;
	bIsAttached = true;
	bIsInBucket = true;

	FTransform BucketTransform = BucketComponent->GetComponentTransform();
	RelativeAttachPosition = BucketTransform.InverseTransformPosition(GetActorLocation());
	RelativeAttachRotation = BucketTransform.GetRotation().Inverse() * GetActorQuat();

	TotalForce = FVector::ZeroVector;
	TotalTorque = FVector::ZeroVector;
}

void AOreActor::DetachFromBucket()
{
	if (AttachedBucket.IsValid())
	{
		LinearVelocity = AttachedBucket->GetComponentVelocity();
		FVector BucketAngVel = FVector::ZeroVector;
		USceneComponent* Comp = AttachedBucket.Get();
		while (Comp)
		{
			AActor* Owner = Comp->GetOwner();
			if (Owner)
			{
				BucketAngVel = FVector::ZeroVector;
				break;
			}
			Comp = Comp->GetAttachParent();
		}
	}

	AttachedBucket = nullptr;
	bIsAttached = false;
	bIsInBucket = false;
}

void AOreActor::UpdateContacts(float DeltaTime)
{
	for (int32 i = Contacts.Num() - 1; i >= 0; i--)
	{
		Contacts[i].ContactAge += DeltaTime;
		if (Contacts[i].ContactAge > 0.1f)
		{
			Contacts.RemoveAt(i);
		}
	}
}
