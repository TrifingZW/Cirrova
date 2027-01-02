#pragma once

#include "CirrovaSimulationTopology.h"

#include <optional>
#include <utility>
#include <vector>

namespace CirrovaSimulation
{
	/** 内核运行时上下文：按端口索引读取载荷与连接状态。 */
	class FKernelContext
	{
	public:
		FKernelContext(const std::vector<FPortId>& InPorts, const FPortPayloads& InPayloads)
			: Ports(InPorts)
			, Payloads(InPayloads)
		{
		}

		FKernelContext(const FTopology& InTopology, const std::vector<FPortId>& InPorts, const FPortPayloads& InPayloads)
			: Ports(InPorts)
			, Payloads(InPayloads)
			, TopologyPtr(&InTopology)
		{
		}

		const FPortPayload* Read(const size_t Index) const
		{
			if (Index >= Ports.size()) { return nullptr; }
			return Payloads.Find(Ports[Index]);
		}

		/** 端口是否存在连接；无拓扑信息时按已连接处理。 */
		bool IsConnected(const size_t Index) const
		{
			if (TopologyPtr == nullptr) { return true; }
			if (Index >= Ports.size()) { return false; }
			const FTopologyPort* Port = TopologyPtr->GetPort(Ports[Index]);
			return Port != nullptr && !Port->ConnectedEdges.empty();
		}

		size_t Size() const { return Ports.size(); }
		bool IsEmpty() const { return Ports.empty(); }

	private:
		const std::vector<FPortId>& Ports;
		const FPortPayloads& Payloads;
		const FTopology* TopologyPtr = nullptr;
	};

	/** 内核内部旋转端口之间的耦合方式。 */
	struct FRotationalCoupling
	{
		enum class EKind
		{
			Rigid,
			Disconnected,
			Ratios,
		};

		EKind Kind = EKind::Rigid;
		/** 显式耦合：`(节点端口索引, 相对首个旋转端口的角速度比)`。 */
		std::vector<std::pair<size_t, float>> Ratios;

		static FRotationalCoupling MakeRigid() { return FRotationalCoupling{}; }

		static FRotationalCoupling MakeDisconnected()
		{
			FRotationalCoupling Coupling;
			Coupling.Kind = EKind::Disconnected;
			return Coupling;
		}

		static FRotationalCoupling MakeRatios(std::vector<std::pair<size_t, float>> InRatios)
		{
			FRotationalCoupling Coupling;
			Coupling.Kind = EKind::Ratios;
			Coupling.Ratios = std::move(InRatios);
			return Coupling;
		}
	};

	/** 1D 旋转域的速度级约束描述。 */
	struct FRotationalConstraint
	{
		enum class EKind
		{
			OpenDifferential,
			Friction,
			VelocityRatio,
		};

		EKind Kind = EKind::Friction;
		/** 开式差速输入端端口索引。 */
		size_t InputPort = 0;
		/** 开式差速输出端端口索引列表。 */
		std::vector<size_t> OutputPorts;
		/** 开式差速输出权重（按 OutputPorts 顺序）；空或非法时求解器按均分处理。 */
		std::vector<float> Weights;
		/** 摩擦约束端口 a。 */
		size_t PortA = 0;
		/** 摩擦约束端口 b；空表示对地制动。 */
		std::optional<size_t> PortB;
		/** 最大传递扭矩（N·m）；非正值表示无约束。 */
		float MaxTorque = 0.0f;
		/** 速度比例约束端口 a：`RatioCoeffA * ω_ratioPortA + RatioCoeffB * ω_ratioPortB = 0`。 */
		size_t RatioPortA = 0;
		/** 速度比例约束端口 b。 */
		size_t RatioPortB = 0;
		/** 速度比例约束端口 a 系数。 */
		float RatioCoeffA = 0.0f;
		/** 速度比例约束端口 b 系数。 */
		float RatioCoeffB = 0.0f;
		/** 开式差速是否按当前体角速度动态重算限滑权重；默认关闭以保持静态权重。 */
		bool bSpeedRatioWeights = false;
		/** 速度比限滑比（>1）；仅在 bSpeedRatioWeights 为真且合法时参与混合。 */
		float LimitedSlipRatio = 1.4f;

		static FRotationalConstraint OpenDifferential(
			const size_t InInputPort,
			std::vector<size_t> InOutputPorts,
			std::vector<float> InWeights
		)
		{
			FRotationalConstraint Constraint;
			Constraint.Kind = EKind::OpenDifferential;
			Constraint.InputPort = InInputPort;
			Constraint.OutputPorts = std::move(InOutputPorts);
			Constraint.Weights = std::move(InWeights);
			return Constraint;
		}

		/** 开式差速 + 速度比动态权重（Jolt 风格限滑）。 */
		static FRotationalConstraint OpenDifferentialWithSpeedBias(
			const size_t InInputPort,
			std::vector<size_t> InOutputPorts,
			std::vector<float> InWeights,
			const float InLimitedSlipRatio = 1.4f
		)
		{
			FRotationalConstraint Constraint = OpenDifferential(
				InInputPort, std::move(InOutputPorts), std::move(InWeights));
			Constraint.bSpeedRatioWeights = true;
			Constraint.LimitedSlipRatio = InLimitedSlipRatio;
			return Constraint;
		}

		static FRotationalConstraint Friction(const size_t InPortA, const std::optional<size_t> InPortB, const float InMaxTorque)
		{
			FRotationalConstraint Constraint;
			Constraint.Kind = EKind::Friction;
			Constraint.PortA = InPortA;
			Constraint.PortB = InPortB;
			Constraint.MaxTorque = InMaxTorque;
			return Constraint;
		}

		/** 速度比例约束：`CoeffA * ω_portA + CoeffB * ω_portB = 0`；MaxTorque<=0 为无界等式。 */
		static FRotationalConstraint VelocityRatio(
			const size_t InPortA,
			const size_t InPortB,
			const float InCoeffA,
			const float InCoeffB,
			const float InMaxTorque = 0.0f
		)
		{
			FRotationalConstraint Constraint;
			Constraint.Kind = EKind::VelocityRatio;
			Constraint.RatioPortA = InPortA;
			Constraint.RatioPortB = InPortB;
			Constraint.RatioCoeffA = InCoeffA;
			Constraint.RatioCoeffB = InCoeffB;
			Constraint.MaxTorque = InMaxTorque;
			return Constraint;
		}
	};

	/** 物理内核统一接口：声明端口与物理能力，不感知拓扑结构。 */
	class CIRROVASIMULATION_API FCirrovaPhysicsKernel
	{
	public:
		virtual ~FCirrovaPhysicsKernel() = default;

		virtual std::vector<FPortDescriptor> PortDescriptors() const = 0;

		/** 旋转部件的转动惯量，非旋转内核保持 0。 */
		virtual float RotationalInertia() const { return 0.0f; }

		/** 内核所在旋转轴的最大角速度上限（rad/s）；0 表示不限。 */
		virtual float MaxAngularVelocity() const { return 0.0f; }

		/** 作用在指定端口上的外力矩，非驱动端口返回 0。 */
		virtual float PortTorque(const FKernelContext& Context, size_t PortIndex) const
		{
			(void)Context;
			(void)PortIndex;
			return 0.0f;
		}

		/** 空间端口在节点本地坐标系中的挂载位姿；未声明时视为单位变换。 */
		virtual std::optional<FFrame> PortMount(size_t PortIndex) const
		{
			(void)PortIndex;
			return std::nullopt;
		}

		/** 内部旋转端口之间的耦合方式。 */
		virtual FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const
		{
			(void)Context;
			return FRotationalCoupling::MakeRigid();
		}

		/** 1D 旋转域的速度级约束。 */
		virtual std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const
		{
			(void)Context;
			return {};
		}

		/** 信号端口转发映射：`(输入端口索引, 输出端口索引)`。 */
		virtual std::vector<std::pair<size_t, size_t>> SignalRoutes() const { return {}; }

		/** 内核在空间连接上附加的相对运动自由度。 */
		virtual FJointDesc SpatialJoint() const { return FJointDesc::Rigid(); }

		/** 是否为空间运动学树的根。 */
		virtual bool IsSpatialRoot() const { return false; }

		/** 驱动空间关节的信号端口索引。 */
		virtual std::optional<size_t> SpatialControlPort() const { return std::nullopt; }
	};
}
