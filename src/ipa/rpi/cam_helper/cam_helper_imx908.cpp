/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, UAB Kurokesu
 *
 * camera helper for imx908 sensor
 */

#include <algorithm>
#include <cmath>

#include "cam_helper.h"

namespace {

using namespace RPiController;

class CamHelperImx908 : public CamHelper
{
public:
	CamHelperImx908();
	uint32_t gainCode(double gain) const override;
	double gain(uint32_t gainCode) const override;

private:
	/*
	 * Smallest difference between the frame length and integration time,
	 * in units of lines.
	 */
	static constexpr int frameIntegrationDiff = 7;

	/* Driver exposes analogue gain only, 0.3 dB per code. */
	static constexpr int maxGainCode = 100;
};

CamHelperImx908::CamHelperImx908()
	: CamHelper({}, frameIntegrationDiff)
{
}

uint32_t CamHelperImx908::gainCode(double gain) const
{
	int code = 66.6667 * std::log10(gain);
	return std::clamp(code, 0, maxGainCode);
}

double CamHelperImx908::gain(uint32_t gainCode) const
{
	return std::pow(10, 0.015 * gainCode);
}

CamHelper *create()
{
	return new CamHelperImx908();
}

RegisterCamHelper reg("imx908", &create);

} /* namespace */
