#include "CirrovaTestScenarios.h"

namespace
{
	/** T32：ABI 7 执行模式解析、能力协商、稳定 ID 唯一性与状态快照。 */
	class FT32ModuleContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT32ModuleContractScenario() : FCirrovaTestScenario(TEXT("T32"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			(void)Harness;
			FLiminalVehicleHandle Vehicle = liminal_vehicle_new();
			if (!Vehicle)
			{
				AddFailure(TEXT("liminal 句柄创建失败"));
				Complete(TEXT(""));
				return;
			}

			const FLiminalPortDescriptor SourcePorts[1] = {
				{ELiminalPortDomain::SignalScalar, ELiminalPortDirection::Output, 1}
			};
			const FLiminalPortDescriptor ModulePorts[2] = {
				{ELiminalPortDomain::SignalScalar, ELiminalPortDirection::Input, 1},
				{ELiminalPortDomain::Rotational1D, ELiminalPortDirection::Bidirectional, 1}
			};
			AddCheck(
				liminal_vehicle_register_module_type(
					Vehicle, 0, ELiminalExecutionClass::Signal, SourcePorts, 1) == ELiminalStatus::Ok,
				TEXT("注册控制源类型失败")
			);
			AddCheck(
				liminal_vehicle_register_module_type(
					Vehicle, 2001, ELiminalExecutionClass::Effector, ModulePorts, 2) == ELiminalStatus::Ok,
				TEXT("注册执行模式测试类型失败")
			);

			const uint32 SignalPorts[1] = {0};
			FLiminalModeDescriptor SignalMode{};
			SignalMode.RequiredCapabilities = 0;
			SignalMode.RequiredPorts = SignalPorts;
			SignalMode.RequiredPortCount = 1;
			SignalMode.ModeId = 1;
			SignalMode.Priority = 0;
			SignalMode.ClassMask = 1u << static_cast<uint32>(ELiminalExecutionClass::Effector);

			const uint32 CombinedPorts[2] = {0, 1};
			FLiminalModeDescriptor CombinedMode{};
			CombinedMode.RequiredCapabilities = 1;
			CombinedMode.RequiredPorts = CombinedPorts;
			CombinedMode.RequiredPortCount = 2;
			CombinedMode.ModeId = 2;
			CombinedMode.Priority = 0;
			CombinedMode.ClassMask = (1u << static_cast<uint32>(ELiminalExecutionClass::Drivetrain1D))
				| (1u << static_cast<uint32>(ELiminalExecutionClass::Effector));

			AddCheck(
				liminal_vehicle_register_module_mode(Vehicle, 2001, &SignalMode) == ELiminalStatus::Ok,
				TEXT("注册信号模式失败")
			);
			AddCheck(
				liminal_vehicle_register_module_mode(Vehicle, 2001, &CombinedMode) == ELiminalStatus::Ok,
				TEXT("注册组合模式失败")
			);

			FLiminalModeDescriptor InvalidMode = SignalMode;
			InvalidMode.ModeId = 0;
			AddCheck(
				liminal_vehicle_register_module_mode(Vehicle, 2001, &InvalidMode) == ELiminalStatus::InvalidArgument,
				TEXT("零模式 ID 未返回 InvalidArgument")
			);
			AddCheck(
				liminal_vehicle_register_module_mode(Vehicle, 9999, &SignalMode) == ELiminalStatus::ModuleTypeNotFound,
				TEXT("未注册类型的模式未返回 ModuleTypeNotFound")
			);

			uint64 SourceNode = 0;
			uint64 ModuleNode = 0;
			uint64 Engine = 0;
			AddCheck(
				liminal_vehicle_add_module(Vehicle, 0, 5000, &SourceNode) == ELiminalStatus::Ok,
				TEXT("添加控制源失败")
			);
			AddCheck(
				liminal_vehicle_add_module(Vehicle, 2001, 5001, &ModuleNode) == ELiminalStatus::Ok,
				TEXT("添加执行模式模块失败")
			);
			AddCheck(
				liminal_vehicle_add_engine(Vehicle, 100.0f, 100.0f, 1.0f, &Engine) == ELiminalStatus::Ok,
				TEXT("添加发动机失败")
			);

			uint64 SourcePort = 0;
			uint64 SignalInput = 0;
			uint64 ShaftPort = 0;
			uint64 EngineShaft = 0;
			AddCheck(liminal_vehicle_port(Vehicle, SourceNode, 0, &SourcePort) == ELiminalStatus::Ok,
				TEXT("读取控制源端口失败"));
			AddCheck(liminal_vehicle_port(Vehicle, ModuleNode, 0, &SignalInput) == ELiminalStatus::Ok,
				TEXT("读取信号输入端口失败"));
			AddCheck(liminal_vehicle_port(Vehicle, ModuleNode, 1, &ShaftPort) == ELiminalStatus::Ok,
				TEXT("读取旋转端口失败"));
			AddCheck(liminal_vehicle_port(Vehicle, Engine, 1, &EngineShaft) == ELiminalStatus::Ok,
				TEXT("读取发动机轴端口失败"));
			AddCheck(
				liminal_vehicle_connect(Vehicle, SourcePort, SignalInput, nullptr) == ELiminalStatus::Ok,
				TEXT("连接信号输入失败")
			);
			AddCheck(
				liminal_vehicle_connect(Vehicle, EngineShaft, ShaftPort, nullptr) == ELiminalStatus::Ok,
				TEXT("连接旋转端口失败")
			);

			AddCheck(liminal_vehicle_recompile(Vehicle) == ELiminalStatus::Ok, TEXT("无能力编译失败"));
			VerifyResolvedMode(Vehicle, 5001, 1,
				1u << static_cast<uint32>(ELiminalExecutionClass::Effector),
				ELiminalExecutionClass::Effector, TEXT("无能力"));

			AddCheck(liminal_vehicle_set_capabilities(Vehicle, 1) == ELiminalStatus::Ok, TEXT("设置能力位失败"));
			AddCheck(liminal_vehicle_recompile(Vehicle) == ELiminalStatus::Ok, TEXT("带能力编译失败"));
			VerifyResolvedMode(Vehicle, 5001, 2,
				(1u << static_cast<uint32>(ELiminalExecutionClass::Drivetrain1D))
					| (1u << static_cast<uint32>(ELiminalExecutionClass::Effector)),
				ELiminalExecutionClass::Drivetrain1D, TEXT("带能力"));

			uint64 Duplicate = 0;
			AddCheck(
				liminal_vehicle_add_module(Vehicle, 2001, 5001, &Duplicate) == ELiminalStatus::Ok,
				TEXT("添加重复稳定 ID 模块失败")
			);
			AddCheck(
				liminal_vehicle_recompile(Vehicle) == ELiminalStatus::CompileFailed,
				TEXT("重复稳定 ID 未在编译期拒绝")
			);
			AddCheck(
				liminal_vehicle_last_error(Vehicle, nullptr, 0) > 0,
				TEXT("重复稳定 ID 失败未记录错误文本")
			);
			AddCheck(
				liminal_vehicle_remove_node(Vehicle, Duplicate) == ELiminalStatus::Ok,
				TEXT("移除重复模块失败")
			);
			AddCheck(liminal_vehicle_recompile(Vehicle) == ELiminalStatus::Ok, TEXT("移除重复模块后编译失败"));
			AddCheck(
				liminal_vehicle_last_error(Vehicle, nullptr, 0) == 0,
				TEXT("编译成功后错误文本未清空")
			);

			AddCheck(
				liminal_vehicle_write_signal(Vehicle, SourcePort, 0.75f) == ELiminalStatus::Ok,
				TEXT("写入源信号失败")
			);
			size_t BlobSize = 0;
			AddCheck(
				liminal_vehicle_state_blob_size(Vehicle, &BlobSize) == ELiminalStatus::Ok && BlobSize > 0,
				TEXT("状态快照大小查询失败")
			);
			TArray<uint8> Blob;
			Blob.SetNumUninitialized(static_cast<int32>(BlobSize));
			size_t Written = 0;
			AddCheck(
				liminal_vehicle_export_state(Vehicle, Blob.GetData(), Blob.Num(), &Written) == ELiminalStatus::Ok
					&& Written == BlobSize,
				TEXT("状态快照导出失败")
			);

			FLiminalVehicleHandle Fork = liminal_vehicle_fork_topology(Vehicle);
			AddCheck(Fork != nullptr, TEXT("分叉拓扑失败"));
			if (Fork)
			{
				AddCheck(
					liminal_vehicle_write_signal(Fork, SourcePort, 0.0f) == ELiminalStatus::Ok,
					TEXT("写入分叉信号失败")
				);
				AddCheck(
					liminal_vehicle_import_state(Fork, Blob.GetData(), Blob.Num()) == ELiminalStatus::Ok,
					TEXT("状态快照导入失败")
				);
				float Restored = 0.0f;
				AddCheck(
					liminal_vehicle_read_signal(Fork, SourcePort, &Restored) == ELiminalStatus::Ok
						&& FMath::IsNearlyEqual(Restored, 0.75f, 1.0e-4f),
					TEXT("状态快照未恢复端口载荷")
				);
				AddCheck(
					liminal_vehicle_import_state(Fork, Blob.GetData(), Blob.Num() - 1) == ELiminalStatus::InvalidState,
					TEXT("截断快照未返回 InvalidState")
				);
				Restored = 0.0f;
				AddCheck(
					liminal_vehicle_read_signal(Fork, SourcePort, &Restored) == ELiminalStatus::Ok
						&& FMath::IsNearlyEqual(Restored, 0.75f, 1.0e-4f),
					TEXT("失败导入修改了运行载荷")
				);
				liminal_vehicle_free(Fork);
			}

			AddMetric(TEXT("state_blob_bytes"), static_cast<double>(BlobSize));
			liminal_vehicle_free(Vehicle);
			Complete(TEXT("执行模式、能力协商、稳定 ID 与状态快照验证通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}

	private:
		void VerifyResolvedMode(
			const FLiminalVehicleHandle Vehicle,
			const uint64 StableId,
			const uint32 ExpectedMode,
			const uint32 ExpectedMask,
			const ELiminalExecutionClass ExpectedClass,
			const TCHAR* Label
		)
		{
			size_t Count = 0;
			if (liminal_vehicle_module_count(Vehicle, &Count) != ELiminalStatus::Ok)
			{
				AddFailure(FString::Printf(TEXT("%s：读取模块数量失败"), Label));
				return;
			}
			for (size_t Index = 0; Index < Count; ++Index)
			{
				FLiminalModuleInfo Info{};
				if (liminal_vehicle_module(Vehicle, Index, &Info) != ELiminalStatus::Ok
					|| Info.StableId != StableId)
				{
					continue;
				}
				AddCheck(
					Info.ExecutionClass == ExpectedClass,
					FString::Printf(TEXT("%s：主执行类别不匹配"), Label)
				);
				uint32 ModeId = 0;
				uint32 ClassMask = 0;
				AddCheck(
					liminal_vehicle_module_mode(Vehicle, Index, &ModeId, &ClassMask) == ELiminalStatus::Ok,
					FString::Printf(TEXT("%s：查询执行模式失败"), Label)
				);
				AddCheck(
					ModeId == ExpectedMode && ClassMask == ExpectedMask,
					FString::Printf(TEXT("%s：模式 %u 掩码 %u，期望 %u/%u"), Label, ModeId, ClassMask, ExpectedMode, ExpectedMask)
				);
				return;
			}
			AddFailure(FString::Printf(TEXT("%s：编译计划缺少稳定 ID %llu"), Label, StableId));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateAbi7Scenario(const FString& Name)
{
	if (Name == TEXT("T32")) { return MakeUnique<FT32ModuleContractScenario>(); }
	return nullptr;
}
