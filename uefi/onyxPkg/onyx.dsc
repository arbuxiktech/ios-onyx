##
#  Copyright (c) 2011 - 2022, ARM Limited. All rights reserved.
#  Copyright (c) 2014, Linaro Limited. All rights reserved.
#  Copyright (c) 2015 - 2020, Intel Corporation. All rights reserved.
#  Copyright (c) 2018, Bingxing Wang. All rights reserved.
#  Copyright (c) Microsoft Corporation.
#
#  SPDX-License-Identifier: BSD-2-Clause-Patent
##

################################################################################
#
# Defines Section - statements that will be processed to create a Makefile.
#
################################################################################
[Defines]
  PLATFORM_NAME                  = onyx
  PLATFORM_GUID                  = 41AD30D5-DD2C-47BB-8508-0E9BA1CB8E1D
  PLATFORM_VERSION               = 0.1
  DSC_SPECIFICATION              = 0x00010005
  OUTPUT_DIRECTORY               = Build/onyxPkg
  SUPPORTED_ARCHITECTURES        = AARCH64
  BUILD_TARGETS                  = RELEASE|DEBUG
  SKUID_IDENTIFIER               = DEFAULT
  FLASH_DEFINITION               = onyxPkg/onyx.fdf
  USE_CUSTOM_DISPLAY_DRIVER      = 0

!include BonitoPkg/BonitoPkg.dsc.inc

[BuildOptions]
  # (ios-hyper) where the boot shim leaves the payload on this phone: the "Kernel" region of MemoryMapLib. The same
  # address as arch/arm64/boot's PAYLOAD_BASE (build: LOADER_CFLAGS) and uefi/onyx/ram_boot_shim.S
  *_*_AARCH64_CC_FLAGS = -DXNU_PAYLOAD_BASE=0xA8000000ULL

[PcdsFixedAtBuild]
  #
  # DDR Memory
  #
  gArmTokenSpaceGuid.PcdSystemMemoryBase|0x80000000

  #
  # UEFI Stack
  #
  gArmPlatformTokenSpaceGuid.PcdCPUCoresStackBase|0xA760D000
  gArmPlatformTokenSpaceGuid.PcdCPUCorePrimaryStackSize|0x40000

  #
  # SMBIOS
  #
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemManufacturer|"Xiaomi"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemModel|"Poco F7"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailModel|"onyx"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailSku|"Poco_F7_onyx"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemBoardModel|"Poco F7"

  #
  # Simple Frame Buffer
  #
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferWidth|1280
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferHeight|2772
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferColorDepth|32
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferDelay|1000          # (ios-hyper) as popsicle: 10 ms per debug line is seconds of black

  #
  # Platform PEI
  #
  gQcomPkgTokenSpaceGuid.PcdPlatformType|"LA"

[LibraryClasses]
  #
  # Memory Libraries
  #
  MemoryMapLib|onyxPkg/Library/MemoryMapLib/MemoryMapLib.inf

  #
  # QCOM Libraries
  #
  ConfigurationMapLib|onyxPkg/Library/ConfigurationMapLib/ConfigurationMapLib.inf

  #
  # (ios-hyper) DEBUG's log is not painted on the screen, over the phone's logo and the boot menu. RELEASE (what onyx
  # runs) has no log and keeps Silicium's BaseSerialPortLibNull.
  #
!if $(TARGET) == DEBUG
  SerialPortLib|onyxPkg/Library/SilentFrameBufferSerialPortLib/SilentFrameBufferSerialPortLib.inf
!endif

[Components]
  #
  # ACPI Tables
  #
  #onyx/AcpiTables.inf
