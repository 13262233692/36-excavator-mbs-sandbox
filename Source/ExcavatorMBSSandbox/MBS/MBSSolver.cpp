#include "MBSSolver.h"
#include "MBSJoint.h"

UMBSSolver::UMBSSolver()
{
	IntegratorType = EMBSIntegratorType::EulerSemiImplicit;
	FixedTimestep = 1.0f / 240.0f;
	MaxSubsteps = 10;
	Gravity = FVector(0, 0, -981.0f);
	GlobalLinearDamping = 0.0f;
	GlobalAngularDamping = 0.0f;
	bIsInitialized = false;
	AccumulatedTime = 0.0f;
	RootBody = nullptr;
}

void UMBSSolver::Initialize()
{
	UpdateBodyIndices();

	for (UMBSRigidBody* Body : Bodies)
	{
		Body->I_i = Body->GetSpatialInertia();
	}

	UpdateBodyTransformsFromState();
	bIsInitialized = true;
}

void UMBSSolver::UpdateBodyIndices()
{
	Bodies.Empty();
	Joints.Empty();

	if (!RootBody) return;

	TArray<UMBSRigidBody*> Queue;
	Queue.Add(RootBody);
	int32 BodyIdx = 0;
	int32 JointIdx = 0;

	while (Queue.Num() > 0)
	{
		UMBSRigidBody* Current = Queue[0];
		Queue.RemoveAt(0);

		Current->BodyIndex = BodyIdx++;
		Bodies.Add(Current);

		for (UMBSJoint* ChildJoint : Current->ChildJoints)
		{
			if (ChildJoint && ChildJoint->ChildBody)
			{
				ChildJoint->JointIndex = JointIdx++;
				Joints.Add(ChildJoint);
				Queue.Add(ChildJoint->ChildBody);
			}
		}
	}
}

UMBSRigidBody* UMBSSolver::AddRigidBody(FName InName, UMBSRigidBody* Parent, const FTransform& RelativeTransform)
{
	UMBSRigidBody* NewBody = NewObject<UMBSRigidBody>(this);
	NewBody->BodyName = InName;
	NewBody->State.Position = RelativeTransform.GetLocation();
	NewBody->State.Rotation = RelativeTransform.GetRotation();

	if (!RootBody)
	{
		RootBody = NewBody;
	}
	else if (Parent)
	{
		FTransform WorldTransform = FTransform(Parent->State.Rotation, Parent->State.Position) * RelativeTransform;
		NewBody->State.Position = WorldTransform.GetLocation();
		NewBody->State.Rotation = WorldTransform.GetRotation();
	}

	return NewBody;
}

UMBSJoint* UMBSSolver::AddJoint(FName InName, EMBSJointType InType, UMBSRigidBody* Parent, UMBSRigidBody* Child,
	const FVector& AnchorOnParent /*= FVector::ZeroVector*/,
	const FVector& AnchorOnChild /*= FVector::ZeroVector*/,
	EMBSJointAxis Axis /*= EMBSJointAxis::Z*/)
{
	if (!Parent || !Child) return nullptr;

	UMBSJoint* NewJoint = nullptr;

	switch (InType)
	{
	case EMBSJointType::Revolute:
		NewJoint = NewObject<UMBSRevoluteJoint>(this);
		break;
	case EMBSJointType::Prismatic:
		NewJoint = NewObject<UMBSPrismaticJoint>(this);
		break;
	case EMBSJointType::Fixed:
		NewJoint = NewObject<UMBSFixedJoint>(this);
		break;
	case EMBSJointType::Spherical:
		NewJoint = NewObject<UMBSSphericalJoint>(this);
		break;
	default:
		NewJoint = NewObject<UMBSFixedJoint>(this);
		break;
	}

	NewJoint->JointName = InName;
	NewJoint->JointAxis = Axis;
	NewJoint->AnchorOnParent = AnchorOnParent;
	NewJoint->AnchorOnChild = AnchorOnChild;
	NewJoint->ParentBody = Parent;
	NewJoint->ChildBody = Child;

	Parent->ChildJoints.Add(NewJoint);
	Child->ParentJoint = NewJoint;

	return NewJoint;
}

void UMBSSolver::Step(float DeltaTime)
{
	if (!bIsInitialized)
	{
		Initialize();
	}

	AccumulatedTime += DeltaTime;
	int32 NumSteps = 0;

	while (AccumulatedTime >= FixedTimestep && NumSteps < MaxSubsteps)
	{
		StepFixed(FixedTimestep);
		AccumulatedTime -= FixedTimestep;
		NumSteps++;
	}
}

void UMBSSolver::StepFixed(float InTimestep)
{
	for (UMBSRigidBody* Body : Bodies)
	{
		Body->PrevState = Body->State;
	}

	ComputeKinematics();
	ComputeForwardDynamics();
	Integrate(InTimestep);

	for (UMBSJoint* Joint : Joints)
	{
		Joint->ApplyJointLimits();
	}

	UpdateBodyTransformsFromState();
}

void UMBSSolver::ComputeKinematics()
{
	for (UMBSJoint* Joint : Joints)
	{
		Joint->q = Joint->JointState.Position;
		Joint->qd = Joint->JointState.Velocity;
		Joint->tau = Joint->JointState.Torque;
		Joint->S = Joint->GetMotionSubspace();
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			Body->X_0_i = FSpatialTransform(Body->State.Rotation, Body->State.Position);
			Body->v_i = Body->GetSpatialVelocity();
		}
		else
		{
			UMBSJoint* Joint = Body->ParentJoint;
			if (!Joint) continue;

			UMBSRigidBody* Parent = Joint->ParentBody;
			Joint->X_p_i = Joint->GetTransformFromParent();

			FSpatialTransform X_parent_0 = Parent->X_0_i;
			Body->X_0_i = X_parent_0 * Joint->X_p_i;

			FSpatialVector vJ = Joint->S * Joint->qd;
			Body->v_i = Joint->X_p_i.Inverse().TransformMotion(Parent->v_i) + vJ;
		}
	}
}

void UMBSSolver::ComputeInverseDynamics()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			Body->a_i = FSpatialVector(FVector::ZeroVector, -Gravity);
		}
		else
		{
			UMBSJoint* Joint = Body->ParentJoint;
			UMBSRigidBody* Parent = Joint->ParentBody;

			FSpatialVector vJ = Joint->S * Joint->qd;
			Joint->c_J = vJ.CrossMotion(Body->v_i);

			FSpatialVector aParent = Joint->X_p_i.Inverse().TransformMotion(Parent->a_i);
			Body->a_i = aParent + Joint->S * Joint->qdd + Joint->c_J;
		}

		FSpatialVector fBias = Body->v_i.CrossForce(Body->I_i.Multiply(Body->v_i));
		FSpatialVector fExt = ComputeGravityWrench(Body);
		fExt.Top += Body->ExternalTorque;
		fExt.Bottom += Body->ExternalForce;

		Body->f_i = Body->I_i.Multiply(Body->a_i) + fBias - fExt;
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector fChild = Joint->X_p_i.TransformForce(Body->f_i);
		Parent->f_i += fChild;
	}

	for (UMBSJoint* Joint : Joints)
	{
		if (!Joint->ChildBody) continue;
		Joint->tau = FVector::DotProduct(Joint->S.Top, Joint->ChildBody->f_i.Top)
				   + FVector::DotProduct(Joint->S.Bottom, Joint->ChildBody->f_i.Bottom);
	}
}

void UMBSSolver::ComputeArticulatedBodyInertia()
{
	for (UMBSRigidBody* Body : Bodies)
	{
		Body->IA_i = FArticulatedBodyInertia::FromSpatialInertia(Body->I_i);
		Body->pA_i = FSpatialVector::Zero();
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector S_local = Joint->S;

		FSpatialVector U_vec = Body->IA_i.Multiply(S_local);
		float D_scalar = S_local.Dot(U_vec);
		float FrictionTorque = Joint->ComputeFrictionTorque(Joint->qd);

		Joint->U = S_local.Dot(Body->IA_i.Multiply(S_local));
		Joint->D = D_scalar;
		Joint->d_inv = (D_scalar > KINDA_SMALL_NUMBER) ? 1.0f / D_scalar : 0.0f;

		FSpatialVector c_J = Body->v_i.CrossMotion(S_local * Joint->qd);
		FSpatialVector pA_local = Body->IA_i.Multiply(c_J) + Body->pA_i;

		Joint->u = Joint->tau - FrictionTorque - S_local.Dot(pA_local);

		FArticulatedBodyInertia IA_plus = Body->IA_i;
		IA_plus.Angular = IA_plus.Angular - (U_vec.Top.ToOrientationQuat().ToMatrix() * (1.0f / D_scalar));
		IA_plus.Linear = IA_plus.Linear - (U_vec.Bottom.ToOrientationQuat().ToMatrix() * (1.0f / D_scalar));
		IA_plus.Coupling = IA_plus.Coupling;

		FSpatialTransform X_joint = Joint->X_p_i;
		FSpatialTransform X_inv = X_joint.Inverse();

		FMatrix R = X_inv.Rotation.ToMatrix();
		FMatrix Rt = R.GetTransposed();
		FVector p = X_inv.Translation;

		FMatrix pcross(
			FVector(0, -p.Z, p.Y),
			FVector(p.Z, 0, -p.X),
			FVector(-p.Y, p.X, 0),
			FVector::ZeroVector
		);

		FArticulatedBodyInertia IA_parent;
		IA_parent.Angular = R * IA_plus.Angular * Rt + pcross * IA_plus.Linear * pcross.GetTransposed()
						  - R * IA_plus.Coupling * pcross.GetTransposed() - pcross * IA_plus.Coupling.GetTransposed() * Rt;
		IA_parent.Linear = R * IA_plus.Linear * Rt;
		IA_parent.Coupling = R * IA_plus.Coupling * Rt - R * IA_plus.Linear * pcross.GetTransposed();

		FSpatialVector pA_parent = X_inv.TransformForce(pA_local + IA_plus.Multiply(c_J));

		Parent->IA_i += IA_parent;
		Parent->pA_i += pA_parent;
	}
}

void UMBSSolver::ComputeForwardDynamics()
{
	ComputeKinematics();
	ComputeArticulatedBodyInertia();

	if (RootBody)
	{
		FSpatialVector fExt = ComputeGravityWrench(RootBody);
		fExt.Top += RootBody->ExternalTorque;
		fExt.Bottom += RootBody->ExternalForce;

		FSpatialVector fBias = RootBody->v_i.CrossForce(RootBody->I_i.Multiply(RootBody->v_i));
		RootBody->a_i = FSpatialVector(FVector::ZeroVector, -Gravity);
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;
		UMBSRigidBody* Parent = Joint->ParentBody;

		FSpatialVector aParent = Joint->X_p_i.Inverse().TransformMotion(Parent->a_i);
		FSpatialVector c_J = Body->v_i.CrossMotion(Joint->S * Joint->qd);

		float FrictionTorque = Joint->ComputeFrictionTorque(Joint->qd);
		float tau_net = Joint->tau - FrictionTorque;

		FSpatialVector U_vec = Body->IA_i.Multiply(Joint->S);
		float D_scalar = Joint->S.Dot(U_vec);

		FSpatialVector a_bias = aParent + c_J;
		FSpatialVector Ia_bias = Body->IA_i.Multiply(a_bias) + Body->pA_i;

		float s_ta = Joint->S.Dot(Ia_bias);
		float qdd_joint = 0.0f;

		if (D_scalar > KINDA_SMALL_NUMBER)
		{
			qdd_joint = (tau_net - s_ta) / D_scalar;
		}

		Joint->qdd = qdd_joint;
		Joint->JointState.Acceleration = qdd_joint;

		Body->a_i = a_bias + Joint->S * qdd_joint;
	}

	for (int32 i = Bodies.Num() - 1; i >= 0; i--)
	{
		UMBSRigidBody* Body = Bodies[i];
		if (Body == RootBody) continue;

		UMBSJoint* Joint = Body->ParentJoint;

		FSpatialVector f_local = Body->IA_i.Multiply(Body->a_i) + Body->pA_i;
		Body->f_i = f_local;

		Joint->JointState.Torque = Joint->S.Dot(f_local);
	}
}

void UMBSSolver::Integrate(float dt)
{
	switch (IntegratorType)
	{
	case EMBSIntegratorType::EulerExplicit:
		IntegrateEulerExplicit(dt);
		break;
	case EMBSIntegratorType::EulerSemiImplicit:
	default:
		IntegrateEulerSemiImplicit(dt);
		break;
	}
}

void UMBSSolver::IntegrateEulerExplicit(float dt)
{
	for (UMBSJoint* Joint : Joints)
	{
		float new_q = Joint->q + Joint->qd * dt;
		float new_qd = Joint->qd + Joint->qdd * dt;

		Joint->q = new_q;
		Joint->qd = new_qd;
		Joint->JointState.Position = new_q;
		Joint->JointState.Velocity = new_qd;
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			FVector NewPos = Body->State.Position + Body->State.LinearVelocity * dt;
			FQuat NewRot = Body->State.Rotation + FQuat(Body->State.AngularVelocity * 0.5f, 0.0f) * Body->State.Rotation * dt;
			NewRot.Normalize();

			FVector NewLinVel = Body->State.LinearVelocity + Body->State.LinearAcceleration * dt;
			FVector NewAngVel = Body->State.AngularVelocity + Body->State.AngularAcceleration * dt;

			if (GlobalLinearDamping > 0.0f)
			{
				NewLinVel *= FMath::Max(0.0f, 1.0f - GlobalLinearDamping * dt);
			}
			if (GlobalAngularDamping > 0.0f)
			{
				NewAngVel *= FMath::Max(0.0f, 1.0f - GlobalAngularDamping * dt);
			}

			Body->State.Position = NewPos;
			Body->State.Rotation = NewRot;
			Body->State.LinearVelocity = NewLinVel;
			Body->State.AngularVelocity = NewAngVel;
		}
	}

	UpdateBodyTransformsFromState();
}

void UMBSSolver::IntegrateEulerSemiImplicit(float dt)
{
	for (UMBSJoint* Joint : Joints)
	{
		float new_qd = Joint->qd + Joint->qdd * dt;
		float new_q = Joint->q + new_qd * dt;

		if (Joint->bEnableLimits)
		{
			float LowerRad = FMath::DegreesToRadians(Joint->LowerLimit);
			float UpperRad = FMath::DegreesToRadians(Joint->UpperLimit);

			if (new_q < LowerRad)
			{
				new_q = LowerRad;
				if (new_qd < 0) new_qd = 0;
			}
			else if (new_q > UpperRad)
			{
				new_q = UpperRad;
				if (new_qd > 0) new_qd = 0;
			}
		}

		Joint->q = new_q;
		Joint->qd = new_qd;
		Joint->JointState.Position = new_q;
		Joint->JointState.Velocity = new_qd;
	}

	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body == RootBody)
		{
			FVector NewLinVel = Body->State.LinearVelocity + Body->State.LinearAcceleration * dt;
			FVector NewAngVel = Body->State.AngularVelocity + Body->State.AngularAcceleration * dt;

			if (GlobalLinearDamping > 0.0f)
			{
				NewLinVel *= FMath::Max(0.0f, 1.0f - GlobalLinearDamping * dt);
			}
			if (GlobalAngularDamping > 0.0f)
			{
				NewAngVel *= FMath::Max(0.0f, 1.0f - GlobalAngularDamping * dt);
			}

			FVector NewPos = Body->State.Position + NewLinVel * dt;
			FQuat NewRot = Body->State.Rotation + FQuat(NewAngVel * 0.5f, 0.0f) * Body->State.Rotation * dt;
			NewRot.Normalize();

			Body->State.Position = NewPos;
			Body->State.Rotation = NewRot;
			Body->State.LinearVelocity = NewLinVel;
			Body->State.AngularVelocity = NewAngVel;
		}
	}

	UpdateBodyTransformsFromState();
}

void UMBSSolver::UpdateBodyTransformsFromState()
{
	if (!RootBody) return;

	RootBody->X_0_i = FSpatialTransform(RootBody->State.Rotation, RootBody->State.Position);

	TArray<UMBSRigidBody*> Queue;
	Queue.Add(RootBody);

	while (Queue.Num() > 0)
	{
		UMBSRigidBody* Current = Queue[0];
		Queue.RemoveAt(0);

		for (UMBSJoint* ChildJoint : Current->ChildJoints)
		{
			if (!ChildJoint || !ChildJoint->ChildBody) continue;

			UMBSRigidBody* Child = ChildJoint->ChildBody;

			ChildJoint->X_p_i = ChildJoint->GetTransformFromParent();
			Child->X_0_i = Current->X_0_i * ChildJoint->X_p_i;

			Child->State.Position = Child->X_0_i.Translation;
			Child->State.Rotation = Child->X_0_i.Rotation;

			FSpatialVector vJ = ChildJoint->S * ChildJoint->qd;
			Child->v_i = ChildJoint->X_p_i.Inverse().TransformMotion(Current->v_i) + vJ;

			Child->State.AngularVelocity = Child->v_i.Top;
			Child->State.LinearVelocity = Child->v_i.Bottom;

			Queue.Add(Child);
		}
	}
}

FSpatialVector UMBSSolver::ComputeGravityWrench(const UMBSRigidBody* Body) const
{
	FSpatialVector Result;
	Result.Bottom = Body->Mass * Gravity;
	Result.Top = FVector::CrossProduct(Body->CenterOfMass, Result.Bottom);
	return Result;
}

void UMBSSolver::SetJointTorqueByName(FName JointName, float Torque)
{
	UMBSJoint* Joint = GetJointByName(JointName);
	if (Joint)
	{
		Joint->SetJointTorque(Torque);
	}
}

float UMBSSolver::GetJointPositionByName(FName JointName) const
{
	UMBSJoint* Joint = GetJointByName(JointName);
	if (Joint)
	{
		return Joint->GetJointPosition();
	}
	return 0.0f;
}

UMBSRigidBody* UMBSSolver::GetBodyByName(FName InName) const
{
	for (UMBSRigidBody* Body : Bodies)
	{
		if (Body && Body->BodyName == InName)
		{
			return Body;
		}
	}
	return nullptr;
}

UMBSJoint* UMBSSolver::GetJointByName(FName InName) const
{
	for (UMBSJoint* Joint : Joints)
	{
		if (Joint && Joint->JointName == InName)
		{
			return Joint;
		}
	}
	return nullptr;
}

void UMBSSolver::ForwardDynamics()
{
	ComputeForwardDynamics();
}

void UMBSSolver::InverseDynamics()
{
	ComputeInverseDynamics();
}
