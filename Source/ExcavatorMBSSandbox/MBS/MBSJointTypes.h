#pragma once

#include "CoreMinimal.h"
#include "Math/MBSMath.h"
#include "MBSJointTypes.generated.h"

UENUM(BlueprintType)
enum class EMBSJointType : uint8
{
	Revolute		UMETA(DisplayName = "Revolute"),
	Prismatic		UMETA(DisplayName = "Prismatic"),
	Fixed			UMETA(DisplayName = "Fixed"),
	Free			UMETA(DisplayName = "Free"),
	Cylindrical		UMETA(DisplayName = "Cylindrical"),
	Universal		UMETA(DisplayName = "Universal"),
	Spherical		UMETA(DisplayName = "Spherical")
};

UENUM(BlueprintType)
enum class EMBSJointAxis : uint8
{
	X		UMETA(DisplayName = "X Axis"),
	Y		UMETA(DisplayName = "Y Axis"),
	Z		UMETA(DisplayName = "Z Axis")
};

USTRUCT(BlueprintType)
struct FMBSJointState
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float Position = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float Velocity = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float Acceleration = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MBS")
	float Torque = 0.0f;
};
