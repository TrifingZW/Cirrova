#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaAuthoring.h"
#include "CirrovaContainerTypes.h"

/** 端口在图画布中的可视几何与状态。 */
struct FCirrovaGraphPinVisual
{
	FName PortName;
	FString Label;
	FString Tooltip;
	bool bInput = true;
	bool bBidirectional = false;
	bool bConnected = false;
	CirrovaContainer::EDomain Domain = CirrovaContainer::EDomain::SignalScalar;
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

/**
 * 纯 C++ 图布局。
 *
 * 只使用快照、校验结果与节点位置生成可绘制几何；不访问 Slate、资产或 EditorData。
 * 节点位置由控制器按 EditorData/自动布局算好后传入，顺序与节点枚举顺序一致：
 * 输入源节点在前，模块节点在后。
 */
class FCirrovaGraphLayout
{
public:
	void Rebuild(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation,
		const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo>& InModuleLibrary,
		const TArray<FVector2D>& NodePositions
	);

	const TArray<FCirrovaGraphNodeVisual>& GetNodes() const { return Nodes; }
	const TArray<FCirrovaGraphEdgeVisual>& GetEdges() const { return Edges; }
	FBox2D GetBounds() const { return Bounds; }

	const FCirrovaGraphNodeVisual* FindNode(int64 StableId) const;
	const FCirrovaGraphPinVisual* FindPin(int64 NodeId, FName PortName, bool bInput) const;

	/** 按端口数量计算节点图空间尺寸（宽 216）。 */
	FVector2D NodeSizeFor(int32 InputPinCount, int32 OutputPinCount) const;

private:
	TArray<FCirrovaGraphNodeVisual> Nodes;
	TArray<FCirrovaGraphEdgeVisual> Edges;
	FBox2D Bounds = FBox2D(ForceInit);
};
