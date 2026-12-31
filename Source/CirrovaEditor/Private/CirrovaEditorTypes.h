#pragma once

#include "CoreMinimal.h"

/** 图内可选元素种类。 */
enum class ECirrovaSelectionKind : uint8
{
	None,
	ModuleNode,
	SourceNode,
	ModuleEdge
};

/** 单个图选择的种类与稳定 ID。 */
struct FCirrovaEditorSelection
{
	ECirrovaSelectionKind Kind = ECirrovaSelectionKind::None;
	int64 Id = 0;

	bool IsValid() const { return Kind != ECirrovaSelectionKind::None && Id != 0; }

	bool operator==(const FCirrovaEditorSelection& Other) const
	{
		return Kind == Other.Kind && Id == Other.Id;
	}
};
