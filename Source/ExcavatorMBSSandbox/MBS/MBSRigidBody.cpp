#include "MBSRigidBody.h"
#include "MBSJoint.h"

UMBSRigidBody::UMBSRigidBody()
{
	BodyName = NAME_None;
	Mass = 1000.0f;
	CenterOfMass = FVector::ZeroVector;
	InertiaDiagonal = FVector(100.0f, 100.0f, 100.0f);
	BodyIndex = -1;
}

FSpatialInertia UMBSRigidBody::GetSpatialInertia() const
{
	return FSpatialInertia(Mass, CenterOfMass, GetInertiaTensor());
}

FMatrix UMBSRigidBody::GetInertiaTensor() const
{
	return FMatrix(
		FVector(InertiaDiagonal.X, 0, 0),
		FVector(0, InertiaDiagonal.Y, 0),
		FVector(0, 0, InertiaDiagonal.Z),
		FVector(0, 0, 0)
	).GetTransposed();
}

FSpatialVector UMBSRigidBody::GetSpatialVelocity() const
{
	return FSpatialVector(State.AngularVelocity, State.LinearVelocity);
}

FSpatialVector UMBSRigidBody::GetSpatialAcceleration() const
{
	return FSpatialVector(State.AngularAcceleration, State.LinearAcceleration);
}

void UMBSRigidBody::SetSpatialVelocity(const FSpatialVector& Velocity)
{
	State.AngularVelocity = Velocity.Top;
	State.LinearVelocity = Velocity.Bottom;
}

void UMBSRigidBody::AddForceAtPoint(const FVector& Force, const FVector& Point)
{
	FVector Radius = Point - State.Position;
	ExternalForce += Force;
	ExternalTorque += FVector::CrossProduct(Radius, Force);
}

void UMBSRigidBody::TransformFromLocalToWorld(const FVector& LocalPoint, FVector& OutWorldPoint) const
{
	OutWorldPoint = State.Rotation.RotateVector(LocalPoint) + State.Position;
}

void UMBSRigidBody::TransformFromWorldToLocal(const FVector& WorldPoint, FVector& OutLocalPoint) const
{
	OutLocalPoint = State.Rotation.UnrotateVector(WorldPoint - State.Position);
}
