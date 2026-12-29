#!/usr/bin/env python
'''
STM32F722 resource tables.

STM32F722 shares its package pin alternate functions, DMA mapping and memory
layout with STM32F732 for the peripherals used by this board.  ChibiOS
selects the F722-specific MCU configuration from the MCU type in hwdef.dat.
'''

from STM32F732xx import ADC1_map, AltFunction_map, DMA_Map, build


mcu = {
    # Put general-purpose SRAM first: ArduCopter's .bss exceeds the 64KB
    # DTCM region. DTCM remains available for DMA-safe allocations.
    'RAM_MAP': [
        (0x20010000, 176, 0),
        (0x20000000, 64, 3),
        (0x2003C000, 16, 0),
    ],
    'EXPECTED_CLOCK': 216000000,
    'DEFINES': {
        'STM32F7': '1',
    },
    # F722 has a single-precision FPU; the M4 build is smaller than M7.
    'CORTEX': 'cortex-m4',
    'CPU_FLAGS': '-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard',
}
