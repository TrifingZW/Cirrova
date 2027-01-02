#pragma once

#include "CirrovaSimulationKernel.h"

#include <vector>

namespace CirrovaSimulation
{
	/** 全油门扭矩曲线采样点。 */
	struct FTorqueCurvePoint
	{
		float SpeedRatio = 0.0f;
		float TorqueScale = 0.0f;
	};

	/** 发动机参数；默认线性衰减、关闭怠速与发动机制动。 */
	struct FEngineParams
	{
		float MaxTorque = 0.0f;
		float MaxAngularVelocity = 0.0f;
		float Inertia = 0.0f;
		float IdleAngularVelocity = 0.0f;
		float IdleTorqueLimit = 0.0f;
		float EngineBrakingTorque = 0.0f;
		std::vector<FTorqueCurvePoint> Curve;

		static FEngineParams Make(const float MaxTorque, const float MaxAngularVelocity, const float Inertia)
		{
			FEngineParams Params;
			Params.MaxTorque = MaxTorque;
			Params.MaxAngularVelocity = MaxAngularVelocity;
			Params.Inertia = Inertia;
			return Params;
		}
	};

	/** 发动机：油门信号输入，单旋转轴输出。 */
	class CIRROVASIMULATION_API FEngineKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t THROTTLE_PORT = 0;
		static constexpr size_t SHAFT_PORT = 1;

		FEngineKernel(float MaxTorque, float MaxAngularVelocity, float Inertia);
		explicit FEngineKernel(const FEngineParams& Params);

		float TorqueScale(float SpeedRatio) const;
		float Torque(float Throttle, float AngularVelocity) const;
		float BrakingTorque(float AngularVelocity) const;

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override;
		float PortTorque(const FKernelContext& Context, size_t PortIndex) const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float Signal(const FKernelContext& Context, size_t Index) const;
		float ShaftAngularVelocity(const FKernelContext& Context) const;

		float MaxTorqueValue = 0.0f;
		float MaxAngularVelocityValue = 0.0f;
		float InertiaValue = 0.0f;
		float IdleAngularVelocity = 0.0f;
		float IdleTorqueLimit = 0.0f;
		float EngineBrakingTorque = 0.0f;
		std::vector<FTorqueCurvePoint> Curve;
	};

	/** 电动机：油门信号输入，按连续转速曲线输出扭矩；自身不反转。 */
	class CIRROVASIMULATION_API FMotorKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t THROTTLE_PORT = 0;
		static constexpr size_t SHAFT_PORT = 1;

		FMotorKernel(float MaxTorque, float MaxRPM, float Inertia);

		float MaxTorque() const { return MaxTorqueValue; }
		float MaxRPM() const { return MaxRPMValue; }
		float TorqueScale(float SpeedRatio) const;
		float Torque(float Throttle, float AngularVelocity) const;

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		float PortTorque(const FKernelContext& Context, size_t PortIndex) const override;

	private:
		float Signal(const FKernelContext& Context, size_t Index) const;
		float ShaftAngularVelocity(const FKernelContext& Context) const;

		float MaxTorqueValue = 0.0f;
		float MaxRPMValue = 0.0f;
		float MaxOmegaValue = 0.0f;
		float InertiaValue = 0.0f;
	};

	/** 轮轴：一路输入分发到多路输出的刚性旋转节点。 */
	class CIRROVASIMULATION_API FAxleKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t INPUT_PORT = 0;
		static size_t OutputPort(const size_t Index) { return Index + 1; }

		FAxleKernel(size_t OutputCount, float Inertia);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }

	private:
		size_t OutputCount = 0;
		float InertiaValue = 0.0f;
	};

	/** 差速器：开式差速 + 摩擦限滑。 */
	class CIRROVASIMULATION_API FDifferentialKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t INPUT_PORT = 0;
		static size_t OutputPort(const size_t Index) { return Index + 1; }

		FDifferentialKernel(size_t OutputCount, float MaxTorque, float Inertia);

		/** 配置开式差速输出权重（按输出端口顺序）；空或非法时由求解器回退均分。 */
		void SetOutputWeights(std::vector<float> InWeights) { OutputWeightsValue = std::move(InWeights); }
		const std::vector<float>& OutputWeights() const { return OutputWeightsValue; }

		/** 配置开式差速按速度比动态重算限滑权重；默认关闭，保持静态权重行为。 */
		void SetSpeedRatioMode(bool bEnable, float InLimitedSlipRatio = 1.4f);
		bool IsSpeedRatioMode() const { return bSpeedRatioMode; }
		bool SpeedRatioMode() const { return bSpeedRatioMode; }
		float LimitedSlipRatio() const { return LimitedSlipRatioValue; }

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		size_t OutputCount = 0;
		float MaxTorqueValue = 0.0f;
		float InertiaValue = 0.0f;
		std::vector<float> OutputWeightsValue;
		bool bSpeedRatioMode = false;
		float LimitedSlipRatioValue = 1.4f;
	};

	/** 履带：驱动端口按轮径比耦合到各轮端口，并以制动信号提供库仑摩擦制动。 */
	class CIRROVASIMULATION_API FTrackKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t DRIVE_PORT = 0;
		static size_t WheelPort(const size_t Index) { return Index + 1; }
		static size_t WHEEL_PORT(const size_t Index) { return Index + 1; }

		explicit FTrackKernel(
			std::vector<float> WheelRatios,
			float InInertia,
			float InMaxBrakeTorque = 0.0f
		);

		size_t WheelCount() const { return WheelRatiosValue.size(); }
		size_t BrakePort() const { return 1 + WheelRatiosValue.size(); }
		const std::vector<float>& WheelRatios() const { return WheelRatiosValue; }

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float Engagement(const FKernelContext& Context) const;

		std::vector<float> WheelRatiosValue;
		float InertiaValue = 0.0f;
		float MaxBrakeTorqueValue = 0.0f;
	};

	/** 履带对：左右驱动端口通过左右比例信号约束速度比（支持原地转向/负比）。 */
	class CIRROVASIMULATION_API FTrackPairKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t LEFT_DRIVE = 0;
		static constexpr size_t RIGHT_DRIVE = 1;
		static constexpr size_t LEFT_RATIO = 2;
		static constexpr size_t RIGHT_RATIO = 3;

		std::vector<FPortDescriptor> PortDescriptors() const override;
		FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;
	};

	/** 车轮：接收驱动力矩，并以库仑摩擦约束提供轴承/滚动阻力矩。 */
	class CIRROVASIMULATION_API FWheelKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t SHAFT_PORT = 0;
		static constexpr size_t MOUNT_PORT = 1;

		FWheelKernel(float Inertia, float FrictionTorque, float Radius, float InMaxAngularVelocity = 0.0f);

		float Radius() const { return RadiusValue; }
		float MaxAngularVelocity() const override { return MaxAngularVelocityValue; }

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		FJointDesc SpatialJoint() const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float InertiaValue = 0.0f;
		float FrictionTorqueValue = 0.0f;
		float RadiusValue = 0.0f;
		float MaxAngularVelocityValue = 0.0f;
	};

	/** 变速箱：挡位信号选择传动比（正值前进、负值倒挡），空挡断开内部耦合。 */
	class CIRROVASIMULATION_API FGearboxKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t GEAR_PORT = 0;
		static constexpr size_t INPUT_PORT = 1;
		static constexpr size_t OUTPUT_PORT = 2;

		FGearboxKernel(
			std::vector<float> InForwardRatios,
			std::vector<float> InReverseRatios,
			float InFinalDriveRatio,
			float InInertia
		);

		size_t ForwardGearCount() const { return ForwardRatiosValue.size(); }
		size_t ReverseGearCount() const { return ReverseRatiosValue.size(); }
		float FinalDriveRatio() const { return FinalDriveValue; }
		const std::vector<float>& ForwardRatios() const { return ForwardRatiosValue; }
		const std::vector<float>& ReverseRatios() const { return ReverseRatiosValue; }

		/** 指定挡位的有效有符号齿比；空挡、越界或非法齿比返回 0。 */
		float GearRatio(int32_t Gear) const;

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const override;

	private:
		std::vector<float> ForwardRatiosValue;
		std::vector<float> ReverseRatiosValue;
		float FinalDriveValue = 1.0f;
		float InertiaValue = 0.0f;
	};

	/** 离合器：按压紧信号在两端轴之间传递摩擦扭矩。 */
	class CIRROVASIMULATION_API FClutchKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t ENGAGE_PORT = 0;
		static constexpr size_t INPUT_PORT = 1;
		static constexpr size_t OUTPUT_PORT = 2;

		FClutchKernel(float MaxTorque, float Inertia);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float RotationalInertia() const override { return InertiaValue; }
		FRotationalCoupling RotationalCoupling(const FKernelContext& Context) const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float Engagement(const FKernelContext& Context) const;

		float MaxTorqueValue = 0.0f;
		float InertiaValue = 0.0f;
	};

	/** 制动器：按制动信号对所在旋转轴施加库仑摩擦约束。 */
	class CIRROVASIMULATION_API FBrakeKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t BRAKE_PORT = 0;
		static constexpr size_t SHAFT_PORT = 1;

		explicit FBrakeKernel(float MaxTorque);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float Engagement(const FKernelContext& Context) const;

		float MaxTorqueValue = 0.0f;
	};

	/** 底盘：空间运动学树的根，暴露一个多连接空间挂载端口。 */
	class CIRROVASIMULATION_API FChassisKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t MOUNT_PORT = 0;

		FChassisKernel() = default;
		explicit FChassisKernel(std::vector<FFrame> InMounts);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		bool IsSpatialRoot() const override { return true; }
	};

	/** 悬挂：底盘与转向节之间的弹簧阻尼平移。 */
	class CIRROVASIMULATION_API FSuspensionKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t TOP_PORT = 0;
		static constexpr size_t BOTTOM_PORT = 1;

		FSuspensionKernel(float Stiffness, float Damping, float RestLength, float MinLength, float MaxLength);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		FJointDesc SpatialJoint() const override;

	private:
		float StiffnessValue = 0.0f;
		float DampingValue = 0.0f;
		float RestLengthValue = 0.0f;
		float MinLengthValue = 0.0f;
		float MaxLengthValue = 0.0f;
	};

	/** 转向节：悬挂与车轮之间的转向轴，并以库仑摩擦约束读取制动信号。 */
	class CIRROVASIMULATION_API FSteeringKnuckleKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t TOP_PORT = 0;
		static constexpr size_t BOTTOM_PORT = 1;
		static constexpr size_t STEERING_PORT = 2;
		static constexpr size_t BRAKE_PORT = 3;
		static constexpr size_t SHAFT_PORT = 4;

		explicit FSteeringKnuckleKernel(float MaxBrakeTorque);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		FJointDesc SpatialJoint() const override;
		std::optional<size_t> SpatialControlPort() const override { return STEERING_PORT; }
		std::vector<FRotationalConstraint> RotationalConstraints(const FKernelContext& Context) const override;

	private:
		float Signal(const FKernelContext& Context, size_t Index) const;

		float MaxBrakeTorqueValue = 0.0f;
	};

	/** 驾驶员输入：输出油门、转向、挡位与制动四路标量信号。 */
	class CIRROVASIMULATION_API FCockpitInputKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t THROTTLE_PORT = 0;
		static constexpr size_t STEERING_PORT = 1;
		static constexpr size_t GEAR_PORT = 2;
		static constexpr size_t BRAKE_PORT = 3;

		std::vector<FPortDescriptor> PortDescriptors() const override;
	};

	/** 信号分发：一路输入复制到多路输出。 */
	class CIRROVASIMULATION_API FSignalSplitterKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t INPUT_PORT = 0;
		static size_t OutputPort(const size_t Index) { return Index + 1; }

		explicit FSignalSplitterKernel(size_t OutputCount);

		std::vector<FPortDescriptor> PortDescriptors() const override;
		std::vector<std::pair<size_t, size_t>> SignalRoutes() const override;

	private:
		size_t OutputCount = 0;
	};

	/** 通用内核：只声明端口，行为由宿主执行器承担。 */
	class CIRROVASIMULATION_API FModuleKernel final : public FCirrovaPhysicsKernel
	{
	public:
		explicit FModuleKernel(std::vector<FPortDescriptor> InPorts);

		std::vector<FPortDescriptor> PortDescriptors() const override;

	private:
		std::vector<FPortDescriptor> PortValues;
	};

	/** 轴负载：按角速度比例查曲线插值，在旋转轴上施加阻碍旋转的负载扭矩。 */
	class CIRROVASIMULATION_API FShaftLoadKernel final : public FCirrovaPhysicsKernel
	{
	public:
		static constexpr size_t SHAFT_PORT = 0;
		static constexpr size_t LOAD_PORT = 1;

		FShaftLoadKernel(
			std::vector<FTorqueCurvePoint> InLoadCurve,
			float InMaxLoadTorqueNm,
			float InReferenceOmegaRadPerSec
		);

		float TorqueScale(float SpeedRatio) const;
		float LoadTorque(float AngularVelocity, float LoadSignal) const;

		std::vector<FPortDescriptor> PortDescriptors() const override;
		float PortTorque(const FKernelContext& Context, size_t PortIndex) const override;

	private:
		float Signal(const FKernelContext& Context, size_t Index, bool& bOutValid) const;

		std::vector<FTorqueCurvePoint> Curve;
		float MaxLoadTorqueNm = 0.0f;
		float ReferenceOmegaRadPerSec = 0.0f;
	};
}
