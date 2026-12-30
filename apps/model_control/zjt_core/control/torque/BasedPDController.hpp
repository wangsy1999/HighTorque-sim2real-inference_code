// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef BASED_PD_CONTROLLER_HPP
#define BASED_PD_CONTROLLER_HPP

#include "../utilityHLQ/utilityHLQ.hpp"

namespace Controller
{

	class PDController
	{
	public:
		PDController();
		PDController(const double dKpIn, const double dKdIn, const double dKiIn);
		~PDController();

		/* ���ÿ��������� ����һ���������ϵ��? */
		// void PDController::setPDParamter(const double dKpIn, const double dKdIn, const double dKiIn);
		void setPDParamter(const double dKpIn, const double dKdIn, const double dKiIn);

		/* ��ȡ������ */
		double getPDControlValue(const double dRefValue, const double dActValue, const double dRefDValue, const double dActDValue);

		/* ��ȡ������ */
		double getIControlValue();

		/* ���PID������ */
		double getPIDControlValue(const double dRefValue, const double dActValue, const double dRefDValue, const double dActDValue);

		/* ��ջ������ */
		void clearErrorTotal();

	private:
		double kp; // ���ɾ���ϵ��
		double kd; // ����ϵ��
		double ki; // ����ϵ��

		double errorP;	   // λ�����?
		double errorV;	   // �ٶ����?
		double errorTotal; // �ۼƵ�λ�����?
	};

	inline PDController::PDController()
	{
		kp = 0.0;
		kd = 0.0;
		ki = 0.0;

		errorP = 0.0; //
		errorV = 0.0; //
		errorTotal = 0.0;
	}

	inline PDController::PDController(const double dKpIn, const double dKdIn, const double dKiIn)
	{
		kp = dKpIn;
		kd = dKdIn;
		ki = dKiIn;
	}

	inline PDController::~PDController()
	{
	}

	inline void PDController::setPDParamter(const double dKpIn, const double dKdIn, const double dKiIn)
	{
		kp = dKpIn;
		kd = dKdIn;
		ki = dKiIn;
	}

	inline double PDController::getPDControlValue(const double dRefValue, const double dActValue, const double dRefDValue, const double dActDValue)
	{
		errorP = dRefValue - dActValue;
		errorV = dRefDValue - dActDValue;
		errorTotal += errorP;
		return kp * errorP + kd * errorV;
	}

	inline double PDController::getIControlValue()
	{
		return utilityHLQ::bound<double>(ki * errorTotal, 200, -200);
	}

	inline double PDController::getPIDControlValue(const double dRefValue, const double dActValue, const double dRefDValue, const double dActDValue)
	{
		errorP = dRefValue - dActValue;
		errorV = dRefDValue - dActDValue;
		errorTotal += errorP;
		return kp * errorP + kd * errorV + ki * errorTotal;
	}

	inline void PDController::clearErrorTotal()
	{
		errorTotal = 0.0;
	}
}

#endif // !BASED_PD_CONTROLLER_HPP
