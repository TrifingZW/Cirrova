#pragma once

#include "CoreMinimal.h"
#include "CirrovaControlGraph.generated.h"

/**
 * 宿主侧控制图：独立于物理图的有向有限数据流。
 *
 * 节点按 `Type` 与 `Operation` 描述，参数为有限 float；反馈环必须经过 `Delay` 或 `Memory` 节点。
 * 编译与求值只在游戏线程运行；输出通过稳定 ID 与命名触发通道映射到物理图信号输入，
 * 不混用物理图边。控制图不访问容器或物理线程。
 */
namespace CirrovaControlGraph
{
	inline constexpr int32 SchemaVersion = 0;
	inline constexpr int32 MaxNodes = 128;
	inline constexpr int32 MaxEdges = 256;
	inline constexpr int32 MaxParameters = 16;
	inline constexpr int32 MaxNameChars = 128;
	inline constexpr int32 MaxDelaySteps = 16;
	inline constexpr int32 MaxSequencerSteps = 16;
	inline constexpr int32 MaxStateMachineStates = 8;
	inline constexpr int32 MaxTransitions = 32;
	inline constexpr int32 MaxJsonChars = 1024 * 1024;

	extern CIRROVA_API const FName TypeInput;
	extern CIRROVA_API const FName TypeConstant;
	extern CIRROVA_API const FName TypeMath;
	extern CIRROVA_API const FName TypeLogic;
	extern CIRROVA_API const FName TypeControl;
	extern CIRROVA_API const FName TypeOutput;

	/** 节点唯一输出端口名。 */
	extern CIRROVA_API const FName PortOut;
	/** 输入端口名按位置：A、B、C。 */
	extern CIRROVA_API const FName PortA;
	extern CIRROVA_API const FName PortB;
	extern CIRROVA_API const FName PortC;

	/** 按节点类型/运算返回规范大小写的参数名；未知参数原样返回。 */
	CIRROVA_API FName CanonicalParameterName(FName Type, FName Operation, FName Parameter);
}

/**
 * 控制图节点。
 *
 * Type/Operation 组合：
 * - Input：Throttle、Steer、Brake、Handbrake、Gear、EngineRPM、Speed、Grounded、
 *   WheelSpeed、SlipRatio、SlipAngle（0 输入，固定宿主输入/遥测）、Sensor（0 输入，
 *   必须设置 `Sensor` 名称并从组件主题传感器表读取，缺失或非有限为 0）。
 * - Constant / Value：输出参数 `Value`（默认 0）。
 * - Math：Add/Subtract/Multiply/Min/Max（A、B）、Divide（A、B；|B| 近零输出 0）、
 *   Clamp（A；Min/Max）、Abs/Sin/Cos（A）、Remap（A；InMin<InMax、OutMin/OutMax）、
 *   Curve（A；Count 2..7、X0..X6/Y0..Y6，X 严格递增，端点外钳制）。
 * - Logic：Compare（A、B；A > B ? 1 : 0）、Select（A 条件 > 0.5，B 真值，C 假值）、
 *   And/Or（A、B）、Not（A）、Hysteresis（A；Low < High，初始 0）、
 *   Latch（A 置位、B 复位，复位优先，初始 0）、Timer（A；Duration，持续高电平达到后输出 1）、
 *   Counter（A 上升沿计数、B 复位；Min/Max/Initial 整数限幅）、
 *   Sequencer（A 上升沿循环推进；Steps 1..MaxSequencerSteps）。
 * - Control：PID（A 目标、B 测量；KP/KI/KD/OutputMin/OutputMax/IntegralMin/IntegralMax）、
 *   Delay（A；InitialValue/Steps，步骤整数 1..MaxDelaySteps，显式反馈断点）、
 *   Memory（A；保持上一拍输入，显式反馈断点）、RateLimit（A；RiseRate/FallRate，按 dt 限速）、
 *   Filter（A；TimeConstant，一阶低通 alpha = dt/(tau+dt)）、
 *   StateMachine（A/B/C 为布尔事件；States 1..MaxStateMachineStates、InitialState；
 *   可选 `Transitions` 按数组顺序优先求值，输出当前状态索引）。
 * - Output / Channel：输入 A；`Channel` 为物理图命名触发通道；节点的 StableId 即输出 ID。
 *
 * 非 Output 节点不得设置 `Channel`；非 Input/Sensor 不得设置 `Sensor`；
 * 非 StateMachine 不得使用 `Transitions`。
 */
/** 有限状态机转移：当前状态 From 在输入事件 Input（0=A,1=B,2=C）为真时转移 To。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaControlGraphTransition
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int32 From = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int32 To = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int32 Input = 0;

	bool operator==(const FCirrovaControlGraphTransition& Other) const
	{
		return From == Other.From && To == Other.To && Input == Other.Input;
	}

	bool operator!=(const FCirrovaControlGraphTransition& Other) const { return !(*this == Other); }
};

USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaControlGraphNode
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName Type = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName Operation = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	TMap<FName, float> Parameters;

	/** 仅 Output 节点使用：映射到的物理图命名触发通道。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName Channel = NAME_None;

	/** 仅 Input/Sensor 使用：主题传感器名称。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName Sensor = NAME_None;

	/** 仅 Control/StateMachine 使用：按声明顺序优先的转移表。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	TArray<FCirrovaControlGraphTransition> Transitions;
};

/** 控制图边：节点唯一输出 PortOut 连接到目标节点输入端口 A/B/C。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaControlGraphEdge
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int64 SourceNode = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName SourcePort = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int64 TargetNode = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	FName TargetPort = NAME_None;
};

/**
 * 独立控制图文档，与物理图分开存储、编译与序列化。
 *
 * Validate 检查静态结构（ID、类型/运算、参数范围、端口/边、必需输入与输出重复绑定）；
 * 反馈环合法性由 FCirrovaControlGraph::Compile 检查（每个环必须经过 Delay 或 Memory）。
 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaControlGraphDocument
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	int32 SchemaVersion = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	TArray<FCirrovaControlGraphNode> Nodes;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|ControlGraph")
	TArray<FCirrovaControlGraphEdge> Edges;

	bool Validate(FString& OutError) const;
	bool ToJson(FString& OutJson, FString& OutError) const;
	static bool FromJson(const FString& Json, FCirrovaControlGraphDocument& Out, FString& OutError);
};

/** 游戏线程采集的宿主输入快照；字段与 Input 运算同名。 */
struct CIRROVA_API FCirrovaControlInputs
{
	float Throttle = 0.0f;
	float Steer = 0.0f;
	float Brake = 0.0f;
	float Handbrake = 0.0f;
	float Gear = 0.0f;
	float EngineRPM = 0.0f;
	/** 底盘线速度（m/s）。 */
	float Speed = 0.0f;
	float Grounded = 0.0f;
	/** 四轮 SurfaceSpeed 平均值（m/s）；无车轮为 0。 */
	float WheelSpeed = 0.0f;
	/** 四轮 |SlipRatio| 最大值。 */
	float SlipRatio = 0.0f;
	/** 四轮 |SlipAngleDegrees| 最大值（度）。 */
	float SlipAngle = 0.0f;
	/** 主题传感器表；仅游戏线程读取，缺失或非有限按 0。 */
	const TMap<FName, float>* Sensors = nullptr;
};

/**
 * 编译后的控制图运行计划。
 *
 * 只在游戏线程求值；输入非有限值按 0 处理，节点输出非有限值钳制为 0。
 * 热替换时 `MigrateStateFrom` 对同 StableId 且同运算的节点保留状态：
 * PID 积分/误差历史保留；Delay 在 Steps 未变时保留缓冲与游标，否则重置为初始值；
 * Filter/RateLimit/Timer/Counter/Sequencer/Hysteresis/StateMachine 仅在相关参数与转移表
 * 一致时保留状态，否则确定性地重置为初始值；其余节点保留上一输出值，未匹配节点重置。
 * 移除节点清除状态，新增节点按初始值开始。
 */
class CIRROVA_API FCirrovaControlGraph
{
public:
	FCirrovaControlGraph();
	~FCirrovaControlGraph();
	FCirrovaControlGraph(const FCirrovaControlGraph&) = delete;
	FCirrovaControlGraph& operator=(const FCirrovaControlGraph&) = delete;
	FCirrovaControlGraph(FCirrovaControlGraph&&) noexcept;
	FCirrovaControlGraph& operator=(FCirrovaControlGraph&&) noexcept;

	/** 编译文档；失败保留本对象原有计划并写入 OutError。 */
	bool Compile(const FCirrovaControlGraphDocument& Document, FString& OutError);

	/** 从上一计划迁移匹配节点的状态；不复制文档身份以外的拓扑。 */
	void MigrateStateFrom(const FCirrovaControlGraph& Previous);

	/** 游戏线程求值；dt 非有限或 <= 0 时跳过本步并保留状态与输出。 */
	void Evaluate(float DeltaTime, const FCirrovaControlInputs& Inputs);

	/** 按 Output 节点的 StableId 查询最近一次求值输出。 */
	bool GetOutput(int64 OutputStableId, float& OutValue) const;

	/** 遍历全部 Output 节点最近一次输出（按输出 StableId 升序）。 */
	void ForEachOutput(TFunctionRef<void(FName Channel, float Value)> Visitor) const;

	bool IsCompiled() const;
	int32 GetNodeCount() const;

private:
	struct FImpl;
	TUniquePtr<FImpl> Impl;
};
