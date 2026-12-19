"""Build the ackman STM32F103RC firmware with arm-none-eabi-gcc (matching .eide/eide.yml)."""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLCHAIN_BIN = Path(r"D:\eide-tools\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin")
CC = TOOLCHAIN_BIN / "arm-none-eabi-gcc.exe"
OBJCOPY = TOOLCHAIN_BIN / "arm-none-eabi-objcopy.exe"
SIZE = TOOLCHAIN_BIN / "arm-none-eabi-size.exe"

BUILD_DIR = ROOT / "build" / "Debug"
OBJ_DIR = BUILD_DIR / "obj"
TARGET_ELF = BUILD_DIR / "ackman.elf"
TARGET_HEX = BUILD_DIR / "ackman.hex"
TARGET_BIN = BUILD_DIR / "ackman.bin"
LINKER_SCRIPT = "eide_gcc/STM32F103RCTx_FLASH.ld"

DEFINES = [
    "-DUSE_HAL_DRIVER",
    "-DSTM32F103xE",
]

INCLUDES = [
    "Core/Inc",
    "Hardware",
    "Drivers/STM32F1xx_HAL_Driver/Inc",
    "Drivers/STM32F1xx_HAL_Driver/Inc/Legacy",
    "Middlewares/Third_Party/FreeRTOS/Source/include",
    "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM3",
    "Drivers/CMSIS/Device/ST/STM32F1xx/Include",
    "Drivers/CMSIS/Include",
    "User",
    "task2",
]

SOURCES = [
    # Startup
    "eide_gcc/startup_stm32f103xe_gcc.s",
    # Application/User/Core
    "Core/Src/main.c",
    "Core/Src/gpio.c",
    "Core/Src/freertos.c",
    "Core/Src/tim.c",
    "Core/Src/usart.c",
    "Core/Src/stm32f1xx_it.c",
    "Core/Src/stm32f1xx_hal_msp.c",
    "Core/Src/stm32f1xx_hal_timebase_tim.c",
    "Core/Src/system_stm32f1xx.c",
    # Drivers/STM32F1xx_HAL_Driver
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c",
    "Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c",
    # Middlewares/FreeRTOS
    "Middlewares/Third_Party/FreeRTOS/Source/croutine.c",
    "Middlewares/Third_Party/FreeRTOS/Source/event_groups.c",
    "Middlewares/Third_Party/FreeRTOS/Source/list.c",
    "Middlewares/Third_Party/FreeRTOS/Source/queue.c",
    "Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c",
    "Middlewares/Third_Party/FreeRTOS/Source/tasks.c",
    "Middlewares/Third_Party/FreeRTOS/Source/timers.c",
    "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM3/port.c",
    # Hardware
    "Hardware/bsp_encoder.c",
    "Hardware/bsp_motor.c",
    "Hardware/bsp_uart.c",
    "Hardware/bsp_bluetooth.c",
    "Hardware/bsp_oled.c",
    # User
    "User/init.c",
    "User/pid.c",
    "User/chassis.c",
    "User/cmd.c",
    "User/display.c",
    # task2
    "task2/task2.c",
]

CPU_FLAGS = ["-mcpu=cortex-m3", "-mthumb"]
CFLAGS = [
    *CPU_FLAGS,
    "-std=gnu99",
    "-O2",
    "-g",
    "-Wall",
    "-ffunction-sections",
    "-fdata-sections",
    *DEFINES,
    *[f"-I{p}" for p in INCLUDES],
]
ASFLAGS = [
    *CPU_FLAGS,
    "-x",
    "assembler-with-cpp",
    "-g",
]
LDFLAGS = [
    *CPU_FLAGS,
    f"-T{LINKER_SCRIPT}",
    "--specs=nano.specs",
    "--specs=nosys.specs",
    "-u",
    "_printf_float",
    "-Wl,--gc-sections",
    "-Wl,--no-warn-rwx-segments",
    f"-Wl,-Map=build/Debug/ackman.map",
]
LDLIBS = ["-lm"]


def run(cmd: list[str]) -> None:
    proc = subprocess.run(cmd, cwd=ROOT)
    if proc.returncode != 0:
        raise SystemExit(proc.returncode)


def main() -> int:
    if not CC.exists():
        print(f"[ERR] Compiler not found: {CC}", file=sys.stderr)
        return 1

    OBJ_DIR.mkdir(parents=True, exist_ok=True)
    objects: list[str] = []

    print(f"[BUILD] Compiling {len(SOURCES)} files for STM32F103RC...")
    for src in SOURCES:
        rel_obj = Path("build/Debug/obj") / Path(src).with_suffix(".o")
        obj_path = ROOT / rel_obj
        obj_path.parent.mkdir(parents=True, exist_ok=True)
        if src.endswith(".s") or src.endswith(".S"):
            cmd = [str(CC), *ASFLAGS, "-c", src, "-o", rel_obj.as_posix()]
        else:
            cmd = [str(CC), *CFLAGS, "-c", src, "-o", rel_obj.as_posix()]
        run(cmd)
        objects.append(rel_obj.as_posix())

    print("[LINK] Linking build/Debug/ackman.elf ...")
    run([str(CC), *objects, *LDFLAGS, "-o", "build/Debug/ackman.elf", *LDLIBS])

    print("[GEN] Generating HEX and BIN ...")
    run([str(OBJCOPY), "-O", "ihex", "build/Debug/ackman.elf", "build/Debug/ackman.hex"])
    run([str(OBJCOPY), "-O", "binary", "build/Debug/ackman.elf", "build/Debug/ackman.bin"])

    print("[SIZE]")
    run([str(SIZE), "build/Debug/ackman.elf"])
    print(f"[OK] Built {TARGET_ELF.relative_to(ROOT).as_posix()}, {TARGET_HEX.relative_to(ROOT).as_posix()}, {TARGET_BIN.relative_to(ROOT).as_posix()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
