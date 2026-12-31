#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaModuleRegistry.h"

/** 模块定义校验问题；bError=false 表示警告。 */
struct FCirrovaModuleDefinitionIssue
{
	FName Code;
	FString Field;
	FString Message;
	bool bError = true;
};

/** 模块定义静态校验、参数值校验与原生描述符转换。 */
namespace CirrovaModuleDefinitionValidation
{
	/** 校验完整模块定义；OutIssues 先重置，再追加全部错误与警告。 */
	void ValidateDefinition(
		const UCirrovaModuleDefinition& Definition,
		const FCirrovaModuleRegistry& Registry,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	);

	/** 按 schema 校验单个参数值（类型、范围、枚举、曲线）；成功时清空 OutError。 */
	bool ValidateParameterValues(
		const FCirrovaDefinitionParameterSchema& Schema,
		const FCirrovaParameterValue& Value,
		FString& OutError
	);

	/** 校验参数覆盖表：未知键拒绝、缺失允许，逐项校验值；成功时清空 OutError。 */
	bool ValidateParameterOverrides(
		const TArray<FCirrovaDefinitionParameterSchema>& Schemas,
		const TMap<FName, FCirrovaParameterValue>& Values,
		FString& OutError
	);

	/** 把反射定义转换为值类型描述符；非 Float 参数无法映射到原生 schema 时跳过。 */
	bool BuildTypeDescriptor(
		const UCirrovaModuleDefinition& Definition,
		FCirrovaModuleTypeDescriptor& OutDescriptor,
		FString& OutError
	);
}
