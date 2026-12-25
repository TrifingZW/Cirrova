#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#ifndef CIRROVACONTAINER_API
#define CIRROVACONTAINER_API
#endif

namespace CirrovaContainer
{
	/** 世代索引的失效值。 */
	constexpr uint32_t InvalidIndex = 0xFFFFFFFFu;

	/** 节点（模块实例）世代句柄；删除后旧句柄自动失效。 */
	struct FNodeId
	{
		uint32_t Index = InvalidIndex;
		uint32_t Generation = 0;

		bool IsValid() const { return Index != InvalidIndex && Generation != 0; }
		uint64_t Raw() const { return (static_cast<uint64_t>(Generation) << 32) | Index; }
		bool operator==(const FNodeId& Other) const { return Index == Other.Index && Generation == Other.Generation; }
		bool operator!=(const FNodeId& Other) const { return !(*this == Other); }
	};

	/** 端口世代句柄。 */
	struct FPortId
	{
		uint32_t Index = InvalidIndex;
		uint32_t Generation = 0;

		bool IsValid() const { return Index != InvalidIndex && Generation != 0; }
		uint64_t Raw() const { return (static_cast<uint64_t>(Generation) << 32) | Index; }
		bool operator==(const FPortId& Other) const { return Index == Other.Index && Generation == Other.Generation; }
		bool operator!=(const FPortId& Other) const { return !(*this == Other); }
	};

	/** 边世代句柄。 */
	struct FEdgeId
	{
		uint32_t Index = InvalidIndex;
		uint32_t Generation = 0;

		bool IsValid() const { return Index != InvalidIndex && Generation != 0; }
		uint64_t Raw() const { return (static_cast<uint64_t>(Generation) << 32) | Index; }
		bool operator==(const FEdgeId& Other) const { return Index == Other.Index && Generation == Other.Generation; }
		bool operator!=(const FEdgeId& Other) const { return !(*this == Other); }
	};

	/** 物理域：决定端口能否连接以及端口载荷语义。 */
	enum class EDomain : int32_t
	{
		Rotational1D = 0,
		Spatial6DoF = 1,
		SignalScalar = 2,
	};

	/** 端口方向。 */
	enum class EDirection : int32_t
	{
		Input = 0,
		Output = 1,
		Bidirectional = 2,
	};

	/** 模块执行类别；容器只写入编译计划，具体执行由宿主负责。 */
	enum class EExecutionClass : uint32_t
	{
		Signal = 0,
		Drivetrain1D = 1,
		SpatialJoint = 2,
		Effector = 3,
		Constraint = 4,
		Substance = 5,
		Presentation = 6,
		Composite = 7,
	};

	inline uint32_t ExecutionClassBit(const EExecutionClass Class)
	{
		return 1u << static_cast<uint32_t>(Class);
	}

	/** 端口描述符：单元实例化时声明的端口配置。 */
	struct FPortDescriptor
	{
		std::string Name;
		EDomain Domain = EDomain::SignalScalar;
		EDirection Direction = EDirection::Input;
		uint32_t MaxConnections = 1;
	};

	/** 外部模块随编译计划暴露的元数据。 */
	struct FModuleMetadata
	{
		uint64_t ModuleType = 0;
		uint64_t StableId = 0;
		EExecutionClass ExecutionClass = EExecutionClass::Effector;
	};

	/** 模块的一种执行模式；编译期按连接与能力解析。 */
	struct FExecutionModeDesc
	{
		uint32_t ModeId = 0;
		int32_t Priority = 0;
		uint32_t ClassMask = 0;
		uint64_t RequiredCapabilities = 0;
		std::vector<uint32_t> RequiredPorts;
		std::vector<uint32_t> ForbiddenPorts;
	};

	/** 端口在一个物理帧内交换的数据。 */
	struct FPortPayload
	{
		EDomain Domain = EDomain::SignalScalar;
		float Signal = 0.0f;
		float Torque = 0.0f;
		float AngularVelocity = 0.0f;
		float Translation[3] = {0.0f, 0.0f, 0.0f};
		float Rotation[4] = {0.0f, 0.0f, 0.0f, 1.0f};

		static FPortPayload ZeroFor(const EDomain InDomain)
		{
			FPortPayload Payload;
			Payload.Domain = InDomain;
			return Payload;
		}

		static FPortPayload MakeSignal(const float Value)
		{
			FPortPayload Payload;
			Payload.Domain = EDomain::SignalScalar;
			Payload.Signal = Value;
			return Payload;
		}

		static FPortPayload MakeRotational(const float InTorque, const float InAngularVelocity)
		{
			FPortPayload Payload;
			Payload.Domain = EDomain::Rotational1D;
			Payload.Torque = InTorque;
			Payload.AngularVelocity = InAngularVelocity;
			return Payload;
		}

		static FPortPayload MakeSpatial(const float (&InTranslation)[3], const float (&InRotation)[4])
		{
			FPortPayload Payload;
			Payload.Domain = EDomain::Spatial6DoF;
			for (int32_t Index = 0; Index < 3; ++Index) { Payload.Translation[Index] = InTranslation[Index]; }
			for (int32_t Index = 0; Index < 4; ++Index) { Payload.Rotation[Index] = InRotation[Index]; }
			return Payload;
		}

		bool operator==(const FPortPayload& Other) const
		{
			if (Domain != Other.Domain || Signal != Other.Signal || Torque != Other.Torque || AngularVelocity != Other.AngularVelocity)
			{
				return false;
			}
			for (int32_t Index = 0; Index < 3; ++Index)
			{
				if (Translation[Index] != Other.Translation[Index]) { return false; }
			}
			for (int32_t Index = 0; Index < 4; ++Index)
			{
				if (Rotation[Index] != Other.Rotation[Index]) { return false; }
			}
			return true;
		}
	};

	/** 刚体变换：f32 平移与四元数，旋转分量顺序 (x, y, z, w)。 */
	struct CIRROVACONTAINER_API FFrame
	{
		float Translation[3] = {0.0f, 0.0f, 0.0f};
		float Rotation[4] = {0.0f, 0.0f, 0.0f, 1.0f};

		static FFrame Identity();
		static FFrame FromTranslation(const float (&InTranslation)[3]);
		FFrame Inverse() const;
		FFrame Then(const FFrame& Other) const;
		bool operator==(const FFrame& Other) const;
	};

	enum class EJointKind : int32_t
	{
		Rigid = 0,
		Revolute = 1,
		PrismaticSpring = 2,
	};

	/** 空间关节描述，关节量定义在子节点本地坐标系。 */
	struct FJointDesc
	{
		EJointKind Kind = EJointKind::Rigid;
		float Axis[3] = {0.0f, 0.0f, 0.0f};
		float Stiffness = 0.0f;
		float Damping = 0.0f;
		float RestLength = 0.0f;
		float MinLength = 0.0f;
		float MaxLength = 0.0f;

		static FJointDesc Rigid()
		{
			return FJointDesc{};
		}

		static FJointDesc Revolute(const float X, const float Y, const float Z)
		{
			FJointDesc Joint;
			Joint.Kind = EJointKind::Revolute;
			Joint.Axis[0] = X;
			Joint.Axis[1] = Y;
			Joint.Axis[2] = Z;
			return Joint;
		}

		static FJointDesc PrismaticSpring(
			const float X,
			const float Y,
			const float Z,
			const float InStiffness,
			const float InDamping,
			const float InRestLength,
			const float InMinLength,
			const float InMaxLength
		)
		{
			FJointDesc Joint;
			Joint.Kind = EJointKind::PrismaticSpring;
			Joint.Axis[0] = X;
			Joint.Axis[1] = Y;
			Joint.Axis[2] = Z;
			Joint.Stiffness = InStiffness;
			Joint.Damping = InDamping;
			Joint.RestLength = InRestLength;
			Joint.MinLength = InMinLength;
			Joint.MaxLength = InMaxLength;
			return Joint;
		}
	};
}
