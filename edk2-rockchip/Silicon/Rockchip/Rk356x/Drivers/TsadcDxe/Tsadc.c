/** @file
 *
 *  Copyright (c) 2021, Jared McNeill <jmcneill@invisible.ca>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#include <Library/BaseLib.h>
#include <Library/DebugLib.h>
#include <Library/GpioLib.h>
#include <Library/IoLib.h>
#include <Library/PcdLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>

#include <IndustryStandard/Rk356x.h>

/* SYS_GRF */
#define GRF_TSADC_CON               (SYS_GRF + 0x0600)
#define  TSADC_ANA_REG(n)           (1U << (n))
#define  TSADC_TSEN                 BIT8

/* TS-ADC */
#define TSADC_USER_CON              (TSADC_BASE + 0x0000)
#define  INTER_PD_SOC_SHIFT         6
#define TSADC_AUTO_CON              (TSADC_BASE + 0x0004)
#define  AUTO_EN                    BIT0
#define  TSADC_Q_SEL                BIT1
#define  SRC0_EN                    BIT4
#define  SRC1_EN                    BIT5
#define  TSHUT_POLARITY_HIGH        BIT8
#define TSADC_INT_EN                (TSADC_BASE + 0x0008)
#define  SHUT_2GPIO_SRC_EN(n)       (1U << (4 + (n)))
#define  SHUT_2CRU_SRC_EN(n)        (1U << (8 + (n)))
#define TSADC_COMP_SHUT(n)          (TSADC_BASE + 0x0040 + (n) * 4)
#define TSADC_HIGHT_INT_DEBOUNCE    (TSADC_BASE + 0x0060)
#define TSADC_HIGHT_TSHUT_DEBOUNCE  (TSADC_BASE + 0x0064)
#define TSADC_AUTO_PERIOD           (TSADC_BASE + 0x0068)
#define TSADC_AUTO_PERIOD_HT        (TSADC_BASE + 0x006C)

#define TSHUT_TEMP                  FixedPcdGet32 (PcdTsadcShutTemp)

/* ADC codes for -40 C .. 125 C in 5 C steps (Linux rk3568_code_table) */
STATIC CONST UINT16 mTsadcCodes[] = {
  1584, 1620, 1652, 1688, 1720, 1756, 1788, 1824, 1856, 1892, 1924, 1956,
  1992, 2024, 2060, 2092, 2128, 2160, 2196, 2228, 2264, 2300, 2332, 2368,
  2400, 2436, 2468, 2500, 2536, 2572, 2604, 2636, 2672, 2704
};

STATIC
UINT32
TsadcTempToCode (
  IN UINT32 MilliCelsius
  )
{
  UINT32 Index;
  UINT32 Rem;

  MilliCelsius = MIN (MilliCelsius, 125000);
  Index = (MilliCelsius + 40000) / 5000;
  Rem = (MilliCelsius + 40000) % 5000;
  if (Index == ARRAY_SIZE (mTsadcCodes) - 1) {
    return mTsadcCodes[Index];
  }
  return mTsadcCodes[Index] + (mTsadcCodes[Index + 1] - mTsadcCodes[Index]) * Rem / 5000;
}

/*
 * Hardware over-temperature shutdown, as rk_tsadcv2_tshut_temp/mode() in
 * Linux: either reset through the CRU, or drive the TSADC_SHUT pin
 * (GPIO0_A1, function 2, "tsadc_shutorg") so the PMIC powers off.
 */
STATIC
VOID
TsadcSetupShutdown (
  VOID
  )
{
  UINT32 Code;
  UINT32 Chan;
  UINT32 IntEn;

  Code = TsadcTempToCode (TSHUT_TEMP);
  IntEn = MmioRead32 (TSADC_INT_EN);
  for (Chan = 0; Chan < 2; Chan++) {
    MmioWrite32 (TSADC_COMP_SHUT (Chan), Code);
    if (FixedPcdGetBool (PcdTsadcShutGpio)) {
      IntEn = (IntEn & ~SHUT_2CRU_SRC_EN (Chan)) | SHUT_2GPIO_SRC_EN (Chan);
    } else {
      IntEn = (IntEn & ~SHUT_2GPIO_SRC_EN (Chan)) | SHUT_2CRU_SRC_EN (Chan);
    }
  }
  MmioWrite32 (TSADC_INT_EN, IntEn);

  if (FixedPcdGetBool (PcdTsadcShutGpio)) {
    GpioPinSetPull (0, GPIO_PIN_PA1, GPIO_PIN_PULL_NONE);
    GpioPinSetFunction (0, GPIO_PIN_PA1, 2);
  }

  DEBUG ((DEBUG_INFO, "TSADC: shutdown at %u mC (code %u) via %a\n", TSHUT_TEMP, Code,
          FixedPcdGetBool (PcdTsadcShutGpio) ? "GPIO" : "CRU"));
}

EFI_STATUS
EFIAPI
InitializeTsadc (
    IN EFI_HANDLE            ImageHandle,
    IN EFI_SYSTEM_TABLE      *SystemTable
    )
{
    UINT32 Index;

    MmioWrite32 (TSADC_USER_CON, 0x3F << INTER_PD_SOC_SHIFT);
    MmioWrite32 (TSADC_AUTO_PERIOD, 1622);
    MmioWrite32 (TSADC_AUTO_PERIOD_HT, 1622);
    MmioWrite32 (TSADC_HIGHT_INT_DEBOUNCE, 4);
    MmioWrite32 (TSADC_HIGHT_TSHUT_DEBOUNCE, 4);
    MmioWrite32 (TSADC_AUTO_CON, SRC0_EN | SRC1_EN |
                 (FixedPcdGetBool (PcdTsadcShutPolarityHigh) ? TSHUT_POLARITY_HIGH : 0));
    if (TSHUT_TEMP != 0) {
        TsadcSetupShutdown ();
    }

    MmioWrite32 (GRF_TSADC_CON, (TSADC_TSEN << 16) | TSADC_TSEN);
    MicroSecondDelay (100);
    for (Index = 0; Index <= 2; Index++) {
        MmioWrite32 (GRF_TSADC_CON, (TSADC_ANA_REG (Index) << 16) | TSADC_ANA_REG (Index));
    }
    MicroSecondDelay (200);

    MmioOr32 (TSADC_AUTO_CON, AUTO_EN | TSADC_Q_SEL);
    MicroSecondDelay (100);

    return EFI_SUCCESS;
}