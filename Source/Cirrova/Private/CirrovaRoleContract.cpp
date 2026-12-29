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
}

namespace CirrovaRoleContract
{
	const TArray<FCirrovaRoleFieldDescriptor>& GetWheelFieldDescriptors()
	{
		return BuildWheelFieldDescriptors();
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
		switch (Type)
		{
		case ECirrovaRoleType::Wheel: return TEXT("Wheel");
		default: return TEXT("Unknown");
		}
	}

	FName GetProviderKindName(const ECirrovaRoleProviderKind Kind)
	{
		switch (Kind)
		{
		case ECirrovaRoleProviderKind::Wheel: return TEXT("Wheel");
		default: return TEXT("Unknown");
		}
	}
}
