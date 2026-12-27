#include "CirrovaTestScenarios.h"

#include "CirrovaDiagnostics.h"
#include "CirrovaTestSupport.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMemory.h"

namespace
{
#pragma region T81 重演射线缓存

	/** T81：重演地面缓存命中、动态地面失效与 CVar 关闭回退。 */
	class FT81ResimRaycastCacheScenario final : public FCirrovaTestScenario
	{
	public:
		FT81ResimRaycastCacheScenario() : FCirrovaTestScenario(TEXT("T81"), 15.0f) {}

		~FT81ResimRaycastCacheScenario() override
		{
			RestoreCVars();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			bOriginalCacheSetting = ReadCVar(TEXT("Cirrova.Net.ResimRaycastCache"), 1) != 0;
			bOriginalForceSetting = ReadCVar(TEXT("Cirrova.Net.DebugForceResimulating"), 0) != 0;
			StartUsedPhysicalMB = static_cast<double>(FPlatformMemory::GetStats().UsedPhysical) / (1024.0 * 1024.0);
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;

			// v0：静态单粒子地面（缓存应可写/命中）。
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			Harness.SetVehicleLabel(0, TEXT("static_ground"));

			// v1：动态盒体地面（动态地面应使缓存失效）。
			const FVector BoxCenter(Origin.X + 3000.0f, Origin.Y, 60.0f);
			const FVector BoxHalfExtent(500.0f, 400.0f, 40.0f);
			Harness.SpawnDynamicBox(FTransform(FQuat::Identity, BoxCenter), BoxHalfExtent, 20000.0f, 1.0f, 1.0f);
			const FTransform BoxTopTransform(
				FQuat::Identity,
				FVector(BoxCenter.X, BoxCenter.Y, BoxCenter.Z + BoxHalfExtent.Z - 50.0f)
			);
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(BoxTopTransform, 0.02f), Setup);
			Harness.SetVehicleLabel(1, TEXT("dynamic_ground"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* StaticVehicle = Harness.GetVehicle(0);
			ACirrovaTestVehicle* DynamicVehicle = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* StaticComponent = StaticVehicle ? StaticVehicle->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* DynamicComponent = DynamicVehicle ? DynamicVehicle->GetVehicleComponent() : nullptr;
			if (!StaticComponent || !DynamicComponent) { return; }
			FCirrovaNetworkBridge* StaticBridge = StaticComponent->GetNetworkBridgeForPhysicsThread();
			FCirrovaNetworkBridge* DynamicBridge = DynamicComponent->GetNetworkBridgeForPhysicsThread();
			if (!StaticBridge || !DynamicBridge) { return; }

			if (!bBaselineCaptured && Elapsed >= 1.3f)
			{
				bBaselineCaptured = true;
				// 车辆落稳后：静态地面出现接触；动态地面已累计缓存失效。
				const FCirrovaTestVehicleSample* StaticLatest = Harness.GetLatest(0);
				const FCirrovaTestVehicleSample* DynamicLatest = Harness.GetLatest(1);
				int32 StaticContact = 0;
				int32 DynamicContact = 0;
				if (StaticLatest) { for (const FCirrovaWheelState& Wheel : StaticLatest->Wheels) { StaticContact += Wheel.bInContact ? 1 : 0; } }
				if (DynamicLatest) { for (const FCirrovaWheelState& Wheel : DynamicLatest->Wheels) { DynamicContact += Wheel.bInContact ? 1 : 0; } }
				AddMetric(TEXT("static_contact_wheels"), StaticContact);
				AddMetric(TEXT("dynamic_contact_wheels"), DynamicContact);
				AddMetric(TEXT("dynamic_invalidations_before"), DynamicBridge->ResimGroundDynamicInvalidations.load());
				AddCheck(StaticContact == 4, TEXT("T81 静态地面车辆未四轮接地"));
				AddCheck(DynamicContact >= 2, TEXT("T81 动态地面车辆未与箱体接触"));
				AddCheck(DynamicBridge->ResimGroundDynamicInvalidations.load() > 0,
					TEXT("T81 动态地面未触发缓存失效计数"));

				StaticHitsBefore = StaticBridge->ResimGroundCacheHits.load();
				StaticMissesBefore = StaticBridge->ResimGroundCacheMisses.load();
				DynamicHitsBefore = DynamicBridge->ResimGroundCacheHits.load();
				DynamicMissesBefore = DynamicBridge->ResimGroundCacheMisses.load();
				ResimCountBefore = UCirrovaDiagnostics::GetResimulatedFrameCount(Harness.GetWorld());

				// 开启强制重演，缓存应命中静态地面；动态地面缓存持续失效。
				WriteCVar(TEXT("Cirrova.Net.DebugForceResimulating"), 1);
				bForceWindow = true;
				PhaseStartTime = Elapsed;
			}

			if (bForceWindow && !bForceWindowChecked && Elapsed >= PhaseStartTime + 0.12f)
			{
				bForceWindowChecked = true;
				WriteCVar(TEXT("Cirrova.Net.DebugForceResimulating"), 0);
				const int32 StaticHits = StaticBridge->ResimGroundCacheHits.load() - StaticHitsBefore;
				const int32 DynamicHits = DynamicBridge->ResimGroundCacheHits.load() - DynamicHitsBefore;
				const int32 DynamicMisses = DynamicBridge->ResimGroundCacheMisses.load() - DynamicMissesBefore;
				const int64 ResimDelta = UCirrovaDiagnostics::GetResimulatedFrameCount(Harness.GetWorld()) - ResimCountBefore;
				AddMetric(TEXT("resim_static_cache_hits"), StaticHits);
				AddMetric(TEXT("resim_dynamic_cache_hits"), DynamicHits);
				AddMetric(TEXT("resim_dynamic_cache_misses"), DynamicMisses);
				AddMetric(TEXT("resim_frame_delta"), static_cast<double>(ResimDelta));
				AddCheck(StaticHits > 0, TEXT("T81 重演帧未命中静态地面缓存平面"));
				AddCheck(DynamicHits == 0, TEXT("T81 动态地面在重演帧不应命中缓存"));
				AddCheck(DynamicMisses > 0, TEXT("T81 动态地面在重演帧应走完整查询回退"));
				AddCheck(ResimDelta > 0, TEXT("T81 强制重演未累计重演帧诊断计数"));

				// 强制重演期间输出被抑制；关闭后应恢复正常输出。
				PhaseStartTime = Elapsed;
			}

			if (bForceWindowChecked && !bResumeChecked && Elapsed >= PhaseStartTime + 0.25f)
			{
				bResumeChecked = true;
				const FCirrovaTestVehicleSample* StaticLatest = Harness.GetLatest(0);
				int32 Contact = 0;
				if (StaticLatest) { for (const FCirrovaWheelState& Wheel : StaticLatest->Wheels) { Contact += Wheel.bInContact ? 1 : 0; } }
				AddMetric(TEXT("resume_contact_wheels"), Contact);
				AddCheck(StaticComponent->GetVehicleTelemetry().bValid, TEXT("T81 重演结束后遥测未恢复有效"));
				AddCheck(Contact >= 3, TEXT("T81 重演结束后静态车辆接触未恢复"));

				// 关闭缓存 CVar：重演帧应全部回退完整查询（命中增量为 0）。
				StaticHitsBefore = StaticBridge->ResimGroundCacheHits.load();
				StaticMissesBefore = StaticBridge->ResimGroundCacheMisses.load();
				WriteCVar(TEXT("Cirrova.Net.ResimRaycastCache"), 0);
				WriteCVar(TEXT("Cirrova.Net.DebugForceResimulating"), 1);
				bDisabledWindow = true;
				PhaseStartTime = Elapsed;
			}

			if (bDisabledWindow && !bDisabledChecked && Elapsed >= PhaseStartTime + 0.12f)
			{
				bDisabledChecked = true;
				WriteCVar(TEXT("Cirrova.Net.DebugForceResimulating"), 0);
				WriteCVar(TEXT("Cirrova.Net.ResimRaycastCache"), bOriginalCacheSetting);
				const int32 StaticHits = StaticBridge->ResimGroundCacheHits.load() - StaticHitsBefore;
				const int32 StaticMisses = StaticBridge->ResimGroundCacheMisses.load() - StaticMissesBefore;
				AddMetric(TEXT("cache_disabled_hits"), StaticHits);
				AddMetric(TEXT("cache_disabled_misses"), StaticMisses);
				AddCheck(StaticHits == 0, TEXT("T81 关闭 ResimRaycastCache 后仍命中缓存"));
				AddCheck(StaticMisses > 0, TEXT("T81 关闭 ResimRaycastCache 后应走完整查询"));
				PhaseStartTime = Elapsed;
			}

			if (bDisabledChecked && Elapsed >= PhaseStartTime + 0.2f)
			{
				RestoreCVars();
				const FPlatformMemoryStats MemoryStats = FPlatformMemory::GetStats();
				AddMetric(TEXT("process_used_physical_mb"), static_cast<double>(MemoryStats.UsedPhysical) / (1024.0 * 1024.0));
				AddMetric(TEXT("process_physical_delta_mb"), static_cast<double>(MemoryStats.UsedPhysical) / (1024.0 * 1024.0) - StartUsedPhysicalMB);
				AddMetric(TEXT("process_peak_physical_mb"), static_cast<double>(MemoryStats.PeakUsedPhysical) / (1024.0 * 1024.0));
				AddMetric(TEXT("process_used_virtual_mb"), static_cast<double>(MemoryStats.UsedVirtual) / (1024.0 * 1024.0));
				AddMetric(TEXT("process_peak_virtual_mb"), static_cast<double>(MemoryStats.PeakUsedVirtual) / (1024.0 * 1024.0));
				Complete(TEXT("重演地面缓存命中/动态地面失效/CVar 关闭回退通过"));
			}
		}

	private:
		static int32 ReadCVar(const TCHAR* Name, const int32 Fallback)
		{
			if (const IConsoleVariable* CVar = IConsoleManager::Get().FindConsoleVariable(Name))
			{
				return CVar->GetInt();
			}
			return Fallback;
		}

		static void WriteCVar(const TCHAR* Name, const int32 Value)
		{
			if (IConsoleVariable* CVar = IConsoleManager::Get().FindConsoleVariable(Name))
			{
				CVar->Set(Value, ECVF_SetByCode);
			}
		}

		void RestoreCVars()
		{
			if (bCVarsRestored) { return; }
			bCVarsRestored = true;
			WriteCVar(TEXT("Cirrova.Net.DebugForceResimulating"), bOriginalForceSetting);
			WriteCVar(TEXT("Cirrova.Net.ResimRaycastCache"), bOriginalCacheSetting);
		}

		bool bOriginalCacheSetting = 1;
		bool bOriginalForceSetting = 0;
		double StartUsedPhysicalMB = 0.0;
		bool bCVarsRestored = false;
		bool bBaselineCaptured = false;
		bool bForceWindow = false;
		bool bForceWindowChecked = false;
		bool bResumeChecked = false;
		bool bDisabledWindow = false;
		bool bDisabledChecked = false;
		float PhaseStartTime = 0.0f;
		int32 StaticHitsBefore = 0;
		int32 StaticMissesBefore = 0;
		int32 DynamicHitsBefore = 0;
		int32 DynamicMissesBefore = 0;
		int64 ResimCountBefore = 0;
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateRaycastCacheScenario(const FString& Name)
	{
		if (Name == TEXT("T81")) { return MakeUnique<FT81ResimRaycastCacheScenario>(); }
		return nullptr;
	}
}
