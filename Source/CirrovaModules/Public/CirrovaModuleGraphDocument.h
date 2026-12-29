#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaModuleGraphDocument.generated.h"

/**
 * Persisted wiring. Control edges carry SignalScalar (each effector has one Trigger input);
 * mechanical edges bind a host anchor's Shaft to a module's Rotational1D Shaft input.
 */
namespace CirrovaModuleGraph
{
	extern CIRROVAMODULES_API const FName SourcePort; // Level
	extern CIRROVAMODULES_API const FName SinkPort;   // Trigger
	extern CIRROVAMODULES_API const FName ShaftPort;  // Shaft
	inline constexpr int32 MaxFanout = 64;
	inline constexpr int32 MaxAnchors = 8;
	inline constexpr int32 SchemaVersion = 0;
	inline constexpr int32 EffectorTypeVersion = 1;
}

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphSource
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Channel = NAME_None;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphModule
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName TypeId = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int32 TypeVersion = 1;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TMap<FName, float> Parameters;

	/** Wiring lives in Edges, not in the legacy TriggerChannel shorthand. */
	FCirrovaModuleConfig ToConfig() const;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphEndpoint
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 NodeId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Port = NAME_None;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphEdge
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Source;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Target;
};

/**
 * Optional host-mechanical anchor. `StableId` is a positive node id unique within the document
 * and disjoint from source/module node ids; `Anchor` names a host-mechanical anchor (e.g. `Pto1`).
 * The host resolves anchor names against its anchor map at compile time.
 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphAnchor
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Anchor = NAME_None;
};

/** Authoring data only. Validate/load on the game thread after module registration. */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleGraphDocument
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int32 SchemaVersion = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 AssemblyId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphSource> Sources;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphModule> Modules;

	/** Includes bindings to disabled modules. Compilers must skip those bindings, not delete them. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphEdge> Edges;

	/** Optional host-mechanical anchor wiring; empty in documents authored before anchors existed. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphAnchor> Anchors;

	bool Validate(FString& OutError) const;
	/** 与 Validate 相同的校验实现，并返回首个错误的机器码与定位目标。 */
	bool ValidateWithDiagnostic(
		FString& OutError,
		FName* OutCode = nullptr,
		int64* OutNodeId = nullptr,
		FName* OutPort = nullptr,
		int64* OutEdgeId = nullptr
	) const;
	bool ToJson(FString& OutJson, FString& OutError) const;
	static bool FromJson(const FString& Json, FCirrovaModuleGraphDocument& Out, FString& OutError);
};
