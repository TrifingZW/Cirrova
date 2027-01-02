#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaSimulationTypes.h"
#include "UObject/SoftObjectPtr.h"

class UTexture2D;

/** 端口在图画布中的可视几何与状态。 */
struct FCirrovaGraphPinVisual
{
	FName PortName;
	FString Label;
	FString Tooltip;
	bool bInput = true;
	bool bBidirectional = false;
	bool bConnected = false;
	CirrovaSimulation::EDomain Domain = CirrovaSimulation::EDomain::SignalScalar;
	int32 MaxConnections = 1;
	int32 UsedConnections = 0;
	FVector2D Position = FVector2D::ZeroVector;
	float Radius = 6.0f;
};

/** 节点在图画布中的可视矩形、端口与状态。 */
struct FCirrovaGraphNodeVisual
{
	int64 StableId = 0;
	FString Title;
	FString Subtitle;
	FString Tooltip;
	TSoftObjectPtr<UTexture2D> Icon;
	FVector2D Min = FVector2D::ZeroVector;
	FVector2D Max = FVector2D::ZeroVector;
	TArray<FCirrovaGraphPinVisual> InputPins;
	TArray<FCirrovaGraphPinVisual> OutputPins;
	FLinearColor HeaderColor = FLinearColor::Gray;
	bool bEnabled = true;
	bool bError = false;
	bool bWarning = false;
	bool bDimmed = false;
};

/** 边在图画布中的三次贝塞尔几何与状态。 */
struct FCirrovaGraphEdgeVisual
{
	int64 EdgeId = 0;
	FVector2D Start = FVector2D::ZeroVector;
	FVector2D End = FVector2D::ZeroVector;
	FVector2D ControlStart = FVector2D::ZeroVector;
	FVector2D ControlEnd = FVector2D::ZeroVector;
	FLinearColor Color = FLinearColor::White;
	bool bError = false;
};

/** 纯 C++ 图布局：只使用快照、校验结果与节点位置生成可绘制几何。 */
class FCirrovaGraphLayout
{
public:
	void Rebuild(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation,
		const TArray<FVector2D>& NodePositions
	);

	const TArray<FCirrovaGraphNodeVisual>& GetNodes() const { return Nodes; }
	const TArray<FCirrovaGraphEdgeVisual>& GetEdges() const { return Edges; }
	FBox2D GetBounds() const { return Bounds; }

	const FCirrovaGraphNodeVisual* FindNode(int64 StableId) const;
	const FCirrovaGraphPinVisual* FindPin(int64 NodeId, FName PortName, bool bInput) const;

	/** 节点在图画布中的尺寸：标题区加上较大一侧引脚列的行数，与渲染后的占位一致。 */
	static FVector2D NodeSizeForPins(int32 InputPinCount, int32 OutputPinCount);

private:
	TArray<FCirrovaGraphNodeVisual> Nodes;
	TArray<FCirrovaGraphEdgeVisual> Edges;
	FBox2D Bounds = FBox2D(ForceInit);
};
