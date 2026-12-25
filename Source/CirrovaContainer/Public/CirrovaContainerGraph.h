#pragma once

#include "CirrovaContainerTypes.h"

#include <memory>
#include <unordered_map>

namespace CirrovaContainer
{
	class IUnit;

	/** 图中的节点实例：世代 ID、孵化出的端口与共享的单元行为。 */
	struct FNode
	{
		FNodeId Id;
		std::vector<FPortId> Ports;
		std::shared_ptr<const IUnit> Unit;
	};

	/** 实例化后的端口状态。 */
	struct FPort
	{
		FPortId Id;
		FNodeId Owner;
		FPortDescriptor Desc;
		std::vector<FEdgeId> ConnectedEdges;
	};

	/** 两个端口之间的连接。 */
	struct FEdge
	{
		FEdgeId Id;
		FPortId SourcePort;
		FPortId TargetPort;
		EDomain Domain = EDomain::SignalScalar;
	};

	/** 多域端口图容器；拓扑是编辑态数据，任何结构变更置脏。 */
	class CIRROVACONTAINER_API FGraph
	{
	public:
		FGraph() = default;

		/** 注册单元并按声明顺序孵化端口。 */
		FNodeId AddNode(std::shared_ptr<const IUnit> Unit);

		/** 移除节点并级联清理其端口与关联边。 */
		bool RemoveNode(FNodeId Node);

		/** 建立端口连接；依次校验自连、物理域、方向与容量。 */
		bool Connect(FPortId Source, FPortId Target, FEdgeId* OutEdge = nullptr, std::string* OutError = nullptr);

		/** 断开一条边并同步两端端口记录。 */
		bool Disconnect(FEdgeId Edge);

		bool IsDirty() const { return bDirty; }
		void ClearDirty() { bDirty = false; }

		/** 两图是否来自同一次拓扑分支。 */
		bool SameLineage(const FGraph& Other) const { return Lineage == Other.Lineage; }

		const FNode* GetNode(FNodeId Node) const;
		const FPort* GetPort(FPortId Port) const;
		const FEdge* GetEdge(FEdgeId Edge) const;

		/** 按节点端口声明顺序读取端口索引；越界返回无效 ID。 */
		FPortId GetNodePort(FNodeId Node, size_t Index) const;

		std::vector<FNodeId> NodeIds() const;
		std::vector<FPortId> PortIds() const;
		std::vector<FEdgeId> EdgeIds() const;

	private:
		template <typename TValue>
		struct TSlot
		{
			TValue Value;
			uint32_t Generation = 0;
			bool bActive = false;
		};

		template <typename TValue, typename TId>
		static TId AllocateSlot(std::vector<TSlot<TValue>>& Slots, std::vector<uint32_t>& FreeList, TValue&& Value);

		std::shared_ptr<const void> Lineage = std::make_shared<const int>(0);
		std::vector<TSlot<FNode>> NodeSlots;
		std::vector<TSlot<FPort>> PortSlots;
		std::vector<TSlot<FEdge>> EdgeSlots;
		std::vector<uint32_t> FreeNodeSlots;
		std::vector<uint32_t> FreePortSlots;
		std::vector<uint32_t> FreeEdgeSlots;
		bool bDirty = false;
	};

	/** 端口载荷表：与拓扑分离，按端口世代句柄存取。 */
	class CIRROVACONTAINER_API FPortPayloads
	{
	public:
		/** 按拓扑对齐槽位：移除失效端口、补齐新端口，已有端口保留当前载荷。 */
		void Rebuild(const FGraph& Graph);

		bool Read(FPortId Port, FPortPayload& Out) const;
		const FPortPayload* Find(FPortId Port) const;

		bool Write(FPortId Port, const FPortPayload& Payload);
		FPortPayload* GetMutable(FPortId Port);

		size_t Num() const { return Slots.size(); }
		void Clear() { Slots.clear(); }

	private:
		std::unordered_map<uint64_t, FPortPayload> Slots;
	};
}
