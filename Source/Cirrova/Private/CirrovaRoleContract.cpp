#include "CirrovaRoleContract.h"

namespace
{
	const TArray<FCirrovaRoleFieldDescriptor>& BuildWheelFieldDescriptors()
	{
		static const TArray<FCirrovaRoleFieldDescriptor> Descriptors = []()
		{
			TArray<FCirrovaRoleFieldDescriptor> Out;
			Out.Reserve(5);

			FCirrovaRoleFieldDescriptor Validity;
			Validity.Field = ECirrovaRoleField::Validity;
			Validity.Name = TEXT("Validity");
			Validity.Unit = ECirrovaRoleValueUnit::Bool;
			Validity.bContinuous = false;
			Validity.Semantics = TEXT("查询状态与样本可用性；区分未绑定、等待本代次样本、有效样本与失效句柄。");
			Out.Add(MoveTemp(Validity));

			FCirrovaRoleFieldDescriptor SteerAngle;
			SteerAngle.Field = ECirrovaRoleField::SteerAngle;
			SteerAngle.Name = TEXT("SteerAngle");
			SteerAngle.Unit = ECirrovaRoleValueUnit::Degrees;
			SteerAngle.bContinuous = true;
			SteerAngle.Semantics = TEXT("转向节当前转角（deg），容器约定正值为右转。");
			Out.Add(MoveTemp(SteerAngle));

			FCirrovaRoleFieldDescriptor SpinAngle;
			SpinAngle.Field = ECirrovaRoleField::SpinAngle;
			SpinAngle.Name = TEXT("SpinAngle");
			SpinAngle.Unit = ECirrovaRoleValueUnit::Radians;
			SpinAngle.bContinuous = true;
			SpinAngle.Semantics = TEXT("车轮自转角累计相位（rad），不回绕；重建时按稳定标识迁移。");
			Out.Add(MoveTemp(SpinAngle));

			FCirrovaRoleFieldDescriptor Travel;
			Travel.Field = ECirrovaRoleField::Travel;
			Travel.Name = TEXT("Travel");
			Travel.Unit = ECirrovaRoleValueUnit::Meters;
			Travel.bContinuous = true;
			Travel.Semantics = TEXT("悬挂有符号行程（m）：自由长度为零位，压缩为正，伸张为负。");
			Out.Add(MoveTemp(Travel));

			FCirrovaRoleFieldDescriptor InContact;
			InContact.Field = ECirrovaRoleField::InContact;
			InContact.Name = TEXT("InContact");
			InContact.Unit = ECirrovaRoleValueUnit::Bool;
			InContact.bContinuous = false;
			InContact.Semantics = TEXT("本物理步是否接地；离散值，不做数值插值，界面表现读取最新有效样本。");
			Out.Add(MoveTemp(InContact));

			return Out;
		}();
		return Descriptors;
	}

	FString WheelFieldDisplayName(const ECirrovaRoleField Field)
	{
		switch (Field)
		{
		case ECirrovaRoleField::Validity: return TEXT("有效性");
		case ECirrovaRoleField::SteerAngle: return TEXT("转向角");
		case ECirrovaRoleField::SpinAngle: return TEXT("自转角");
		case ECirrovaRoleField::Travel: return TEXT("悬挂行程");
		case ECirrovaRoleField::InContact: return TEXT("接地");
		default: return TEXT("未知字段");
		}
	}

	FCirrovaRoleFieldInfo MakeRoleFieldInfo(
		const TCHAR* Name,
		const TCHAR* DisplayName,
		const ECirrovaRoleValueUnit Unit,
		const bool bContinuous,
		const TCHAR* Semantics = TEXT("")
	)
	{
		FCirrovaRoleFieldInfo Info;
		Info.Name = FName(Name);
		Info.DisplayName = DisplayName;
		Info.Unit = Unit;
		Info.bContinuous = bContinuous;
		Info.Semantics = Semantics;
		return Info;
	}

	const TArray<FCirrovaRoleTypeDescriptor>& BuildRoleTypeDescriptors()
	{
		static const TArray<FCirrovaRoleTypeDescriptor> Descriptors = []()
		{
			TArray<FCirrovaRoleTypeDescriptor> Out;
			Out.Reserve(6);

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Wheel;
				Descriptor.TypeName = TEXT("Wheel");
				Descriptor.DisplayName = TEXT("车轮");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Wheel);
				for (const FCirrovaRoleFieldDescriptor& Field : BuildWheelFieldDescriptors())
				{
					FCirrovaRoleFieldInfo& Info = Descriptor.Fields.AddDefaulted_GetRef();
					Info.Name = Field.Name;
					Info.DisplayName = WheelFieldDisplayName(Field.Field);
					Info.Unit = Field.Unit;
					Info.bContinuous = Field.bContinuous;
					Info.Semantics = Field.Semantics;
				}
				Out.Add(MoveTemp(Descriptor));
			}

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Shaft;
				Descriptor.TypeName = TEXT("Shaft");
				Descriptor.DisplayName = TEXT("传动轴");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Module);
				Descriptor.Fields.Add(MakeRoleFieldInfo(TEXT("OmegaRadPerSec"), TEXT("角速度"), ECirrovaRoleValueUnit::None, true, TEXT("rad/s")));
				Descriptor.Fields.Add(MakeRoleFieldInfo(TEXT("AngleRad"), TEXT("转角"), ECirrovaRoleValueUnit::Radians, true, TEXT("rad")));
				Descriptor.Fields.Add(MakeRoleFieldInfo(TEXT("TorqueNm"), TEXT("扭矩"), ECirrovaRoleValueUnit::None, true, TEXT("N·m")));
				Out.Add(MoveTemp(Descriptor));
			}

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Signal;
				Descriptor.TypeName = TEXT("Signal");
				Descriptor.DisplayName = TEXT("信号");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Module);
				Descriptor.Fields.Add(MakeRoleFieldInfo(TEXT("Value"), TEXT("标量值"), ECirrovaRoleValueUnit::None, true));
				Out.Add(MoveTemp(Descriptor));
			}

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Module;
				Descriptor.TypeName = TEXT("Module");
				Descriptor.DisplayName = TEXT("模块");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Module);
				Descriptor.bDynamicFields = true;
				Out.Add(MoveTemp(Descriptor));
			}

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Chassis;
				Descriptor.TypeName = TEXT("Chassis");
				Descriptor.DisplayName = TEXT("车体");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Module);
				Out.Add(MoveTemp(Descriptor));
			}

			{
				FCirrovaRoleTypeDescriptor Descriptor;
				Descriptor.Type = ECirrovaRoleType::Engine;
				Descriptor.TypeName = TEXT("Engine");
				Descriptor.DisplayName = TEXT("发动机");
				Descriptor.AllowedProviders.Add(ECirrovaRoleProviderKind::Module);
				Descriptor.bDynamicFields = true;
				Out.Add(MoveTemp(Descriptor));
			}

			return Out;
		}();
		return Descriptors;
	}
}

namespace CirrovaRoleContract
{
	const TArray<FCirrovaRoleFieldDescriptor>& GetWheelFieldDescriptors()
	{
		return BuildWheelFieldDescriptors();
	}

	const TArray<FCirrovaRoleTypeDescriptor>& GetRoleTypeDescriptors()
	{
		return BuildRoleTypeDescriptors();
	}

	const FCirrovaRoleTypeDescriptor* FindRoleTypeDescriptor(const ECirrovaRoleType Type)
	{
		for (const FCirrovaRoleTypeDescriptor& Descriptor : GetRoleTypeDescriptors())
		{
			if (Descriptor.Type == Type) { return &Descriptor; }
		}
		return nullptr;
	}

	const TArray<FCirrovaRoleFieldInfo>& GetRoleFieldInfos(const ECirrovaRoleType Type)
	{
		static const TArray<FCirrovaRoleFieldInfo> Empty;
		const FCirrovaRoleTypeDescriptor* Descriptor = FindRoleTypeDescriptor(Type);
		return Descriptor ? Descriptor->Fields : Empty;
	}

	bool IsRoleTypeSupported(const ECirrovaRoleType Type)
	{
		return FindRoleTypeDescriptor(Type) != nullptr;
	}

	bool IsProviderKindAllowed(const ECirrovaRoleType Type, const ECirrovaRoleProviderKind Kind)
	{
		const FCirrovaRoleTypeDescriptor* Descriptor = FindRoleTypeDescriptor(Type);
		return Descriptor && Descriptor->AllowedProviders.Contains(Kind);
	}

	bool IsRoleTypeNameValid(const ECirrovaRoleType Type)
	{
		const FCirrovaRoleTypeDescriptor* Descriptor = FindRoleTypeDescriptor(Type);
		return Descriptor && !Descriptor->TypeName.IsNone();
	}

	const FCirrovaRoleFieldDescriptor* FindField(const ECirrovaRoleType Type, const ECirrovaRoleField Field)
	{
		if (Type != ECirrovaRoleType::Wheel) { return nullptr; }
		for (const FCirrovaRoleFieldDescriptor& Descriptor : GetWheelFieldDescriptors())
		{
			if (Descriptor.Field == Field) { return &Descriptor; }
		}
		return nullptr;
	}

	FName GetRoleTypeName(const ECirrovaRoleType Type)
	{
		if (const FCirrovaRoleTypeDescriptor* Descriptor = FindRoleTypeDescriptor(Type))
		{
			return Descriptor->TypeName;
		}
		return TEXT("Unknown");
	}

	FName GetProviderKindName(const ECirrovaRoleProviderKind Kind)
	{
		switch (Kind)
		{
		case ECirrovaRoleProviderKind::Wheel: return TEXT("Wheel");
		case ECirrovaRoleProviderKind::Module: return TEXT("Module");
		default: return TEXT("Unknown");
		}
	}
}
