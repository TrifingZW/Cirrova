#pragma once

#include <cstdint>

namespace CirrovaSimulation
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
}
