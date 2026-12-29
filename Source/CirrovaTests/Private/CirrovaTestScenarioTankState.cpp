#include "CirrovaTestScenarios.h"

#include "CirrovaTestPumpExample.h"

#include <initializer_list>
#include <limits>
#include <utility>

namespace
{
	using namespace CirrovaTestPump;

	constexpr float T151Tolerance = 1.0e-6f;

	bool T151Approx(const float A, const float B, const float Tolerance = T151Tolerance)
	{
		return FMath::IsFinite(A) && FMath::IsFinite(B) && FMath::Abs(A - B) <= Tolerance;
	}

	FQuotaRequest T151Request(const int64 PumpStableId, const float MaxM3)
	{
		FQuotaRequest Request;
		Request.PumpStableId = PumpStableId;
		Request.MaxM3 = MaxM3;
		return Request;
	}

	TArray<FPumpProduction> T151Productions(
		std::initializer_list<std::pair<int64, float>> Entries
	)
	{
		TArray<FPumpProduction> Result;
		Result.Reserve(static_cast<int32>(Entries.size()));
		for (const std::pair<int64, float>& Entry : Entries)
		{
			FPumpProduction Production;
			Production.PumpStableId = Entry.first;
			Production.VolumeM3 = Entry.second;
			Result.Add(Production);
		}
		return Result;
	}

	struct FTableSummary
	{
		float CapacityM3 = 0.0f;
		float StoredM3 = 0.0f;
		float BypassedM3 = 0.0f;
		float TotalExtractedM3 = 0.0f;
		float TotalAdmittedM3 = 0.0f;
		float ReservedM3 = 0.0f;
		float FreeM3 = 0.0f;
		uint64 BusinessGeneration = 0;
		uint64 NextWindowId = 0;
		uint64 ConfirmedWindowId = 0;
		int32 CommittedWindows = 0;
		int32 PendingWindows = 0;
		int32 Reservations = 0;
		int32 Receipts = 0;

		bool operator==(const FTableSummary& Other) const
		{
			return CapacityM3 == Other.CapacityM3
				&& StoredM3 == Other.StoredM3
				&& BypassedM3 == Other.BypassedM3
				&& TotalExtractedM3 == Other.TotalExtractedM3
				&& TotalAdmittedM3 == Other.TotalAdmittedM3
				&& ReservedM3 == Other.ReservedM3
				&& FreeM3 == Other.FreeM3
				&& BusinessGeneration == Other.BusinessGeneration
				&& NextWindowId == Other.NextWindowId
				&& ConfirmedWindowId == Other.ConfirmedWindowId
				&& CommittedWindows == Other.CommittedWindows
				&& PendingWindows == Other.PendingWindows
				&& Reservations == Other.Reservations
				&& Receipts == Other.Receipts;
		}
	};

	FTableSummary Summarize(const FCirrovaPumpTankOwner& Owner)
	{
		const FCirrovaPumpTankOwnerState State = Owner.SaveState();
		FTableSummary Summary;
		Summary.CapacityM3 = Owner.GetCapacityM3();
		Summary.StoredM3 = Owner.GetStoredM3();
		Summary.BypassedM3 = Owner.GetBypassedM3();
		Summary.TotalExtractedM3 = Owner.GetTotalExtractedM3();
		Summary.TotalAdmittedM3 = Owner.GetTotalAdmittedM3();
		Summary.ReservedM3 = Owner.GetReservedM3();
		Summary.FreeM3 = Owner.GetFreeM3();
		Summary.BusinessGeneration = Owner.GetBusinessGeneration();
		Summary.NextWindowId = Owner.GetNextWindowId();
		Summary.ConfirmedWindowId = Owner.GetConfirmedWindowId();
		Summary.CommittedWindows = Owner.GetCommittedWindowCount();
		Summary.PendingWindows = Owner.GetBufferedWindowCount();
		Summary.Reservations = State.Reservations.Num();
		Summary.Receipts = State.ExtractionReceipts.Num();
		return Summary;
	}

	class FT151TankStateScenario final : public FCirrovaTestScenario
	{
	public:
		FT151TankStateScenario() : FCirrovaTestScenario(TEXT("T151"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			CheckEmptySnapshot();
			CheckFullSnapshot();
			CheckMainFlowAndRejections();
			CheckGenerationInteraction();
			Complete(TEXT("T151 tank ledger versioned save/restore, rejection, idempotency and boundary cases passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}

		void CheckEmptySnapshot()
		{
			FCirrovaPumpTankOwner Owner(0.005f);
			const FCirrovaPumpTankOwnerState Saved = Owner.SaveState();
			AddCheck(Saved.Version == FCirrovaPumpTankOwnerState::CurrentVersion,
				TEXT("T151 empty snapshot version mismatch"));
			AddCheck(T151Approx(Saved.CapacityM3, 0.005f)
				&& T151Approx(Saved.StoredM3, 0.0f)
				&& T151Approx(Saved.BypassedM3, 0.0f)
				&& T151Approx(Saved.TotalExtractedM3, 0.0f)
				&& T151Approx(Saved.TotalAdmittedM3, 0.0f)
				&& Saved.BusinessGeneration == 1
				&& Saved.NextWindowId == 1
				&& Saved.ConfirmedWindowId == 0
				&& Saved.CommittedWindows.IsEmpty()
				&& Saved.PendingWindows.IsEmpty()
				&& Saved.Reservations.IsEmpty()
				&& Saved.ExtractionReceipts.IsEmpty(),
				TEXT("T151 empty snapshot fields mismatch"));

			FCirrovaPumpTankOwner Restored;
			FString Error;
			const bool bRestored = Restored.RestoreState(Saved, &Error);
			AddCheck(bRestored && Error.IsEmpty(), TEXT("T151 empty snapshot restore failed: ") + Error);
			AddCheck(Summarize(Restored) == Summarize(Owner),
				TEXT("T151 empty snapshot restored summary mismatch"));
			AddMetric(TEXT("t151_empty_capacity_m3"), Restored.GetCapacityM3());

			AddCheck(Restored.CommitProducedVolume(1, 0.001f) == EIntervalResult::Applied,
				TEXT("T151 commit after empty restore not applied"));
			AddCheck(T151Approx(Restored.GetStoredM3(), 0.001f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.001f)
				&& T151Approx(Restored.GetStoredM3() + Restored.GetTotalExtractedM3() + Restored.GetBypassedM3(), 0.001f)
				&& Restored.GetConfirmedWindowId() == 1
				&& Restored.GetNextWindowId() == 2,
				TEXT("T151 empty snapshot continuation mismatch"));
		}

		void CheckFullSnapshot()
		{
			FCirrovaPumpTankOwner Owner(0.002f);
			AddCheck(Owner.CommitProducedVolume(1, 0.002f) == EIntervalResult::Applied,
				TEXT("T151 full snapshot setup commit not applied"));
			const FCirrovaPumpTankOwnerState Saved = Owner.SaveState();
			AddCheck(T151Approx(Saved.StoredM3, Saved.CapacityM3)
				&& T151Approx(Saved.StoredM3, 0.002f)
				&& T151Approx(Saved.TotalAdmittedM3, 0.002f)
				&& T151Approx(Saved.BypassedM3, 0.0f)
				&& Saved.CommittedWindows.Num() == 1,
				TEXT("T151 full snapshot fields mismatch"));

			FCirrovaPumpTankOwner Restored;
			FString Error;
			const bool bRestored = Restored.RestoreState(Saved, &Error);
			AddCheck(bRestored && Error.IsEmpty(), TEXT("T151 full snapshot restore failed: ") + Error);
			AddCheck(Summarize(Restored) == Summarize(Owner),
				TEXT("T151 full snapshot restored summary mismatch"));
			AddCheck(T151Approx(Restored.GetFreeM3(), 0.0f),
				TEXT("T151 full snapshot restored free capacity nonzero"));

			AddCheck(Restored.CommitProducedVolume(2, 0.001f) == EIntervalResult::Applied,
				TEXT("T151 full snapshot overflow commit not applied"));
			AddCheck(T151Approx(Restored.GetStoredM3(), 0.002f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.002f)
				&& T151Approx(Restored.GetBypassedM3(), 0.001f)
				&& T151Approx(Restored.GetTotalExtractedM3(), 0.0f)
				&& T151Approx(
					Restored.GetStoredM3() + Restored.GetTotalExtractedM3() + Restored.GetBypassedM3(),
					0.003f),
				TEXT("T151 full snapshot overflow conservation mismatch"));
			AddMetric(TEXT("t151_full_capacity_m3"), Saved.CapacityM3);
			AddMetric(TEXT("t151_full_restored_stored_m3"), Saved.StoredM3);
		}

		void CheckMainFlowAndRejections()
		{
			FCirrovaPumpTankOwner Owner(0.01f);
			TArray<FQuotaRequest> Window1Requests;
			Window1Requests.Add(T151Request(11, 0.003f));
			Window1Requests.Add(T151Request(12, 0.003f));
			const TArray<FQuotaGrant> Window1Grants = Owner.ReserveWindow(1, Window1Requests);
			AddCheck(Window1Grants.Num() == 2
				&& T151Approx(Window1Grants[0].GrantedM3, 0.003f)
				&& T151Approx(Window1Grants[1].GrantedM3, 0.003f),
				TEXT("T151 window 1 reservation mismatch"));
			EIntervalResult IntervalOutcome = EIntervalResult::Invalid;
			FWindowSettlement Window1Settlement = Owner.CommitWindow(
				1,
				T151Productions({ { 11, 0.004f }, { 12, 0.003f } }),
				&IntervalOutcome);
			AddCheck(IntervalOutcome == EIntervalResult::Applied
				&& Window1Settlement.bApplied
				&& T151Approx(Window1Settlement.ProducedM3, 0.007f)
				&& T151Approx(Window1Settlement.AdmittedM3, 0.006f)
				&& T151Approx(Window1Settlement.BypassedM3, 0.001f)
				&& T151Approx(Owner.GetStoredM3(), 0.006f)
				&& T151Approx(Owner.GetBypassedM3(), 0.001f)
				&& Owner.GetConfirmedWindowId() == 1
				&& Owner.GetNextWindowId() == 2,
				TEXT("T151 window 1 settlement mismatch"));

			const FExtractionReceipt Extraction = Owner.Extract(77, 0.002f);
			AddCheck(Extraction.bAccepted && !Extraction.bAlreadyApplied
				&& T151Approx(Extraction.DispensedM3, 0.002f)
				&& T151Approx(Extraction.RemainingM3, 0.004f)
				&& T151Approx(Owner.GetStoredM3(), 0.004f)
				&& T151Approx(Owner.GetTotalExtractedM3(), 0.002f),
				TEXT("T151 extraction before snapshot mismatch"));

			TArray<FQuotaRequest> Window3Requests;
			Window3Requests.Add(T151Request(11, 0.001f));
			Window3Requests.Add(T151Request(12, 0.001f));
			const TArray<FQuotaGrant> Window3Grants = Owner.ReserveWindow(3, Window3Requests);
			AddCheck(Window3Grants.Num() == 2
				&& T151Approx(Window3Grants[0].GrantedM3, 0.001f)
				&& T151Approx(Window3Grants[1].GrantedM3, 0.001f),
				TEXT("T151 window 3 reservation mismatch"));
			TArray<FQuotaRequest> Window4Requests;
			Window4Requests.Add(T151Request(11, 0.002f));
			const TArray<FQuotaGrant> Window4Grants = Owner.ReserveWindow(4, Window4Requests);
			AddCheck(Window4Grants.Num() == 1 && T151Approx(Window4Grants[0].GrantedM3, 0.002f),
				TEXT("T151 window 4 reservation mismatch"));
			AddCheck(T151Approx(Owner.GetReservedM3(), 0.004f)
				&& T151Approx(Owner.GetFreeM3(), 0.002f),
				TEXT("T151 reservation accounting mismatch"));

			IntervalOutcome = EIntervalResult::Invalid;
			Owner.CommitWindow(
				3,
				T151Productions({ { 11, 0.001f }, { 12, 0.001f } }),
				&IntervalOutcome);
			AddCheck(IntervalOutcome == EIntervalResult::Buffered
				&& Owner.GetBufferedWindowCount() == 1
				&& T151Approx(Owner.GetStoredM3(), 0.004f)
				&& Owner.GetConfirmedWindowId() == 1
				&& Owner.GetNextWindowId() == 2,
				TEXT("T151 buffered window snapshot setup mismatch"));

			const FCirrovaPumpTankOwnerState Saved = Owner.SaveState();
			AddCheck(Saved.Version == FCirrovaPumpTankOwnerState::CurrentVersion
				&& T151Approx(Saved.CapacityM3, 0.01f)
				&& Saved.BusinessGeneration == 1
				&& Saved.NextWindowId == 2
				&& Saved.ConfirmedWindowId == 1
				&& T151Approx(Saved.StoredM3, 0.004f)
				&& T151Approx(Saved.BypassedM3, 0.001f)
				&& T151Approx(Saved.TotalExtractedM3, 0.002f)
				&& T151Approx(Saved.TotalAdmittedM3, 0.006f),
				TEXT("T151 saved scalar state mismatch"));
			AddCheck(Saved.CommittedWindows.Num() == 1
				&& Saved.CommittedWindows[0].WindowId == 1
				&& Saved.CommittedWindows[0].Generation == 1
				&& T151Approx(Saved.CommittedWindows[0].Settlement.StoredAfterM3, 0.006f),
				TEXT("T151 saved committed window record mismatch"));
			AddCheck(Saved.PendingWindows.Num() == 1
				&& Saved.PendingWindows[0].WindowId == 3
				&& Saved.PendingWindows[0].Productions.Num() == 2,
				TEXT("T151 saved pending window record mismatch"));
			AddCheck(Saved.Reservations.Num() == 2
				&& Saved.Reservations[0].WindowId == 3
				&& Saved.Reservations[1].WindowId == 4
				&& Saved.Reservations[0].Grants.Num() == 2
				&& Saved.Reservations[1].Grants.Num() == 1,
				TEXT("T151 saved reservation records mismatch"));
			AddCheck(Saved.ExtractionReceipts.Num() == 1
				&& Saved.ExtractionReceipts[0].RequestId == 77
				&& T151Approx(Saved.ExtractionReceipts[0].DispensedM3, 0.002f),
				TEXT("T151 saved extraction receipt mismatch"));

			// 丢弃原账本，用默认新账本从快照恢复（默认构造无显式容量，采用快照容量）。
			FCirrovaPumpTankOwner Restored;
			FString RestoreError;
			const bool bRestored = Restored.RestoreState(Saved, &RestoreError);
			AddCheck(bRestored && RestoreError.IsEmpty(),
				TEXT("T151 restore failed: ") + RestoreError);
			AddCheck(Summarize(Restored) == Summarize(Owner),
				TEXT("T151 restored summary mismatch"));
			AddCheck(Restored.GetNextWindowId() == 2
				&& Restored.GetConfirmedWindowId() == 1
				&& T151Approx(Restored.GetStoredM3(), 0.004f)
				&& Restored.GetCommittedWindowCount() == 1
				&& Restored.GetBufferedWindowCount() == 1,
				TEXT("T151 restored getters mismatch"));
			FWindowSettlement RestoredWindow1;
			AddCheck(Restored.TryGetCommittedWindow(1, RestoredWindow1)
				&& T151Approx(RestoredWindow1.ProducedM3, 0.007f)
				&& T151Approx(RestoredWindow1.StoredAfterM3, 0.006f),
				TEXT("T151 restored committed window lookup mismatch"));
			FExtractionReceipt RestoredReceipt;
			AddCheck(Restored.TryGetExtractionReceipt(77, RestoredReceipt)
				&& T151Approx(RestoredReceipt.DispensedM3, 0.002f),
				TEXT("T151 restored extraction receipt lookup mismatch"));

			// 重送已提交窗口：Duplicate 且不重复入账。
			IntervalOutcome = EIntervalResult::Invalid;
			const FWindowSettlement ResentWindow1 = Restored.CommitWindow(
				1,
				T151Productions({ { 11, 0.004f }, { 12, 0.003f } }),
				&IntervalOutcome);
			AddCheck(IntervalOutcome == EIntervalResult::Duplicate
				&& ResentWindow1.bAlreadyApplied
				&& !ResentWindow1.bApplied
				&& T151Approx(Restored.GetStoredM3(), 0.004f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.006f)
				&& T151Approx(Restored.GetBypassedM3(), 0.001f)
				&& Restored.GetCommittedWindowCount() == 1,
				TEXT("T151 resend committed window after restore double counted"));

			// 重复 RequestId 取水：幂等且不重复扣减。
			const FExtractionReceipt RepeatedExtraction = Restored.Extract(77, 0.002f);
			AddCheck(RepeatedExtraction.bAccepted
				&& RepeatedExtraction.bAlreadyApplied
				&& T151Approx(RepeatedExtraction.DispensedM3, 0.002f)
				&& T151Approx(RepeatedExtraction.RemainingM3, 0.004f)
				&& T151Approx(Restored.GetStoredM3(), 0.004f)
				&& T151Approx(Restored.GetTotalExtractedM3(), 0.002f),
				TEXT("T151 repeated extraction after restore not idempotent"));

			// 继续顺序结算：窗口 2 应用并排空窗口 3，再结算窗口 4 与取水。
			IntervalOutcome = EIntervalResult::Invalid;
			Restored.CommitWindow(2, T151Productions({ { 11, 0.001f } }), &IntervalOutcome);
			AddCheck(IntervalOutcome == EIntervalResult::Applied
				&& T151Approx(Restored.GetStoredM3(), 0.007f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.009f)
				&& T151Approx(Restored.GetBypassedM3(), 0.001f)
				&& Restored.GetConfirmedWindowId() == 3
				&& Restored.GetNextWindowId() == 4
				&& Restored.GetCommittedWindowCount() == 3
				&& Restored.GetBufferedWindowCount() == 0
				&& T151Approx(Restored.GetReservedM3(), 0.002f)
				&& T151Approx(Restored.GetFreeM3(), 0.001f),
				TEXT("T151 continued sequential settlement / pending drain mismatch"));

			IntervalOutcome = EIntervalResult::Invalid;
			Restored.CommitWindow(4, T151Productions({ { 11, 0.002f } }), &IntervalOutcome);
			AddCheck(IntervalOutcome == EIntervalResult::Applied
				&& T151Approx(Restored.GetStoredM3(), 0.009f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.011f)
				&& Restored.GetConfirmedWindowId() == 4
				&& Restored.GetNextWindowId() == 5
				&& T151Approx(Restored.GetReservedM3(), 0.0f),
				TEXT("T151 continued window 4 settlement mismatch"));
			const FExtractionReceipt NewExtraction = Restored.Extract(78, 0.001f);
			AddCheck(NewExtraction.bAccepted
				&& T151Approx(NewExtraction.DispensedM3, 0.001f)
				&& T151Approx(NewExtraction.RemainingM3, 0.008f)
				&& T151Approx(Restored.GetStoredM3(), 0.008f)
				&& T151Approx(Restored.GetTotalExtractedM3(), 0.003f)
				&& T151Approx(Restored.GetBypassedM3(), 0.001f)
				&& T151Approx(
					Restored.GetStoredM3() + Restored.GetTotalExtractedM3() + Restored.GetBypassedM3(),
					0.012f),
				TEXT("T151 continued extraction and conservation mismatch"));
			AddMetric(TEXT("t151_good_capacity_m3"), Saved.CapacityM3);
			AddMetric(TEXT("t151_good_stored_m3"), Saved.StoredM3);
			AddMetric(TEXT("t151_good_committed_windows"), Saved.CommittedWindows.Num());
			AddMetric(TEXT("t151_good_pending_windows"), Saved.PendingWindows.Num());
			AddMetric(TEXT("t151_good_reservations"), Saved.Reservations.Num());
			AddMetric(TEXT("t151_good_receipts"), Saved.ExtractionReceipts.Num());
			AddMetric(TEXT("t151_continue_stored_m3"), Restored.GetStoredM3());
			AddMetric(TEXT("t151_continue_produced_m3"),
				Restored.GetStoredM3() + Restored.GetTotalExtractedM3() + Restored.GetBypassedM3());

			// 拒绝路径：每个坏快照必须返回 false + 原因，且目标账本保持原状态（全有或全无）。
			FCirrovaPumpTankOwner RejectTarget(0.01f);
			AddCheck(RejectTarget.CommitProducedVolume(1, 0.001f) == EIntervalResult::Applied
				&& RejectTarget.CommitProducedVolume(2, 0.001f) == EIntervalResult::Applied,
				TEXT("T151 reject target setup commit failed"));
			const FExtractionReceipt TargetReceipt = RejectTarget.Extract(5, 0.0005f);
			AddCheck(TargetReceipt.bAccepted, TEXT("T151 reject target setup extract failed"));
			const FTableSummary TargetBefore = Summarize(RejectTarget);
			AddCheck(T151Approx(TargetBefore.StoredM3, 0.0015f)
				&& RejectTarget.GetConfirmedWindowId() == 2
				&& RejectTarget.GetNextWindowId() == 3,
				TEXT("T151 reject target initial state mismatch"));

			int32 RejectedCases = 0;
			const auto CheckRejected = [this, &RejectTarget, &TargetBefore, &RejectedCases](
				const FCirrovaPumpTankOwnerState& BadState,
				const TCHAR* ExpectedToken,
				const TCHAR* Label)
			{
				FString Error;
				const bool bAccepted = RejectTarget.RestoreState(BadState, &Error);
				++RejectedCases;
				AddCheck(!bAccepted && !Error.IsEmpty() && Error.Contains(ExpectedToken),
					FString::Printf(
						TEXT("T151 reject case '%s' mismatch: accepted=%d error='%s'"),
						Label,
						bAccepted ? 1 : 0,
						*Error));
				AddCheck(Summarize(RejectTarget) == TargetBefore,
					FString::Printf(TEXT("T151 reject case '%s' mutated target ledger"), Label));
			};

			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.Version = 99;
				CheckRejected(Bad, TEXT("版本"), TEXT("version"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.CapacityM3 = 0.0f;
				CheckRejected(Bad, TEXT("容量"), TEXT("zero_capacity"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.CapacityM3 = std::numeric_limits<float>::quiet_NaN();
				CheckRejected(Bad, TEXT("容量"), TEXT("nan_capacity"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.StoredM3 = std::numeric_limits<float>::quiet_NaN();
				CheckRejected(Bad, TEXT("非有限"), TEXT("nan_stored"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.BypassedM3 = -0.001f;
				CheckRejected(Bad, TEXT("负值"), TEXT("negative_bypass"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.StoredM3 = 0.02f;
				CheckRejected(Bad, TEXT("超过容量"), TEXT("stored_over_capacity"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.BusinessGeneration = 0;
				CheckRejected(Bad, TEXT("业务代次"), TEXT("zero_generation"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.ConfirmedWindowId = Bad.NextWindowId;
				CheckRejected(Bad, TEXT("游标"), TEXT("confirmed_ge_next"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.NextWindowId = Bad.ConfirmedWindowId + 2;
				CheckRejected(Bad, TEXT("游标"), TEXT("next_not_confirmed_plus_one"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.CommittedWindows.Pop();
				CheckRejected(Bad, TEXT("已提交窗口记录"), TEXT("committed_count_mismatch"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.CommittedWindows[0].Settlement.ProducedM3 = 0.02f;
				CheckRejected(Bad, TEXT("守恒"), TEXT("window_conservation"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.PendingWindows[0].WindowId = Saved.NextWindowId;
				CheckRejected(Bad, TEXT("未来缓冲窗口"), TEXT("pending_cursor"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.Reservations[0].WindowId = Saved.ConfirmedWindowId;
				CheckRejected(Bad, TEXT("配额预留"), TEXT("reservation_cursor"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.Reservations[0].Grants[0].GrantedM3 = 10.0f;
				CheckRejected(Bad, TEXT("不兼容"), TEXT("reservation_over_capacity"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.ExtractionReceipts[0].DispensedM3 = 0.005f;
				CheckRejected(Bad, TEXT("回执"), TEXT("receipt_over_request"));
			}
			{
				FCirrovaPumpTankOwnerState Bad = Saved;
				Bad.TotalAdmittedM3 += 0.001f;
				CheckRejected(Bad, TEXT("汇总"), TEXT("admitted_sum_mismatch"));
			}
			{
				// 容量与当前显式配置不兼容：同一快照恢复到 0.02 容量目标必须拒绝且目标不变。
				FCirrovaPumpTankOwner CapacityTarget(0.02f);
				const FTableSummary CapacityTargetBefore = Summarize(CapacityTarget);
				FString CapacityError;
				const bool bAccepted = CapacityTarget.RestoreState(Saved, &CapacityError);
				AddCheck(!bAccepted
					&& CapacityError.Contains(TEXT("容量"))
					&& CapacityError.Contains(TEXT("不兼容"))
					&& Summarize(CapacityTarget) == CapacityTargetBefore,
					TEXT("T151 capacity-incompatible restore was not rejected or mutated target"));
				++RejectedCases;
			}
			AddMetric(TEXT("t151_rejected_cases"), RejectedCases);
			AddCheck(RejectedCases == 17, TEXT("T151 rejected case count mismatch"));

			// 拒绝后目标账本仍可继续顺序结算。
			AddCheck(RejectTarget.CommitProducedVolume(3, 0.001f) == EIntervalResult::Applied
				&& T151Approx(RejectTarget.GetStoredM3(), 0.0025f)
				&& T151Approx(RejectTarget.GetTotalExtractedM3(), 0.0005f)
				&& T151Approx(RejectTarget.GetTotalAdmittedM3(), 0.003f)
				&& T151Approx(RejectTarget.GetStoredM3() + RejectTarget.GetTotalExtractedM3(), 0.003f)
				&& RejectTarget.GetConfirmedWindowId() == 3
				&& RejectTarget.GetNextWindowId() == 4,
				TEXT("T151 reject target continuation failed"));
		}

		void CheckGenerationInteraction()
		{
			// 重建一个快照并在恢复后切换业务代次。
			FCirrovaPumpTankOwner Original(0.01f);
			Original.CommitProducedVolume(1, 0.003f);
			Original.Extract(9, 0.001f);
			const FCirrovaPumpTankOwnerState Saved = Original.SaveState();
			AddCheck(Saved.BusinessGeneration == 1
				&& T151Approx(Saved.StoredM3, 0.002f)
				&& T151Approx(Saved.TotalExtractedM3, 0.001f),
				TEXT("T151 generation snapshot setup mismatch"));

			FCirrovaPumpTankOwner Restored;
			FString Error;
			AddCheck(Restored.RestoreState(Saved, &Error) && Error.IsEmpty(),
				TEXT("T151 generation snapshot restore failed: ") + Error);
			AddCheck(Restored.GetBusinessGeneration() == 1
				&& T151Approx(Restored.GetStoredM3(), 0.002f)
				&& Restored.GetConfirmedWindowId() == 1,
				TEXT("T151 generation restored values mismatch"));

			Restored.SetBusinessGeneration(2);
			AddCheck(Restored.GetBusinessGeneration() == 2
				&& T151Approx(Restored.GetCapacityM3(), 0.01f)
				&& T151Approx(Restored.GetStoredM3(), 0.0f)
				&& T151Approx(Restored.GetBypassedM3(), 0.0f)
				&& T151Approx(Restored.GetTotalExtractedM3(), 0.0f)
				&& T151Approx(Restored.GetTotalAdmittedM3(), 0.0f)
				&& Restored.GetConfirmedWindowId() == 0
				&& Restored.GetNextWindowId() == 1
				&& Restored.GetCommittedWindowCount() == 0
				&& Restored.GetBufferedWindowCount() == 0,
				TEXT("T151 generation switch after restore did not reset ledger state"));
			FExtractionReceipt ClearedReceipt;
			AddCheck(!Restored.TryGetExtractionReceipt(9, ClearedReceipt),
				TEXT("T151 generation switch did not clear extraction receipts"));

			AddCheck(Restored.CommitProducedVolume(1, 0.001f) == EIntervalResult::Applied
				&& T151Approx(Restored.GetStoredM3(), 0.001f),
				TEXT("T151 new generation window after restore failed"));
			Restored.SetBusinessGeneration(2);
			AddCheck(T151Approx(Restored.GetStoredM3(), 0.001f)
				&& Restored.GetConfirmedWindowId() == 1,
				TEXT("T151 same generation switch after restore was not idempotent"));
			AddCheck(Restored.CommitProducedVolume(1, 0.001f) == EIntervalResult::Duplicate
				&& T151Approx(Restored.GetStoredM3(), 0.001f),
				TEXT("T151 same generation resend after restore was not duplicate"));

			// 恢复旧代次快照后覆盖当前代次状态，再次切换代次清空。
			AddCheck(Restored.RestoreState(Saved, &Error) && Error.IsEmpty(),
				TEXT("T151 restoring older generation snapshot failed: ") + Error);
			AddCheck(Restored.GetBusinessGeneration() == 1
				&& T151Approx(Restored.GetStoredM3(), 0.002f)
				&& Restored.GetConfirmedWindowId() == 1,
				TEXT("T151 old generation snapshot restore mismatch"));
			Restored.SetBusinessGeneration(3);
			AddCheck(Restored.GetBusinessGeneration() == 3
				&& T151Approx(Restored.GetStoredM3(), 0.0f)
				&& Restored.GetConfirmedWindowId() == 0
				&& Restored.GetNextWindowId() == 1
				&& Restored.GetCommittedWindowCount() == 0
				&& Restored.GetBufferedWindowCount() == 0
				&& T151Approx(Restored.GetCapacityM3(), 0.01f),
				TEXT("T151 generation switch after older snapshot restore failed"));
			AddMetric(TEXT("t151_generation_after_restore"), static_cast<double>(Saved.BusinessGeneration));
			AddMetric(TEXT("t151_generation_after_switch"), static_cast<double>(Restored.GetBusinessGeneration()));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateTankStateScenario(const FString& Name)
{
	if (Name == TEXT("T151"))
	{
		return MakeUnique<FT151TankStateScenario>();
	}
	return nullptr;
}
