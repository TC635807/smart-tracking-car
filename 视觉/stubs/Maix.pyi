"""CanMV / MaixPy Maix 硬件外设模块类型存根。"""
from typing import Any

class GPIO:
    GPIO0: int
    GPIO1: int
    GPIO2: int
    GPIO3: int
    GPIO4: int
    GPIO5: int
    GPIO6: int
    GPIO7: int
    GPIOHS0: int
    GPIOHS1: int
    GPIOHS2: int
    GPIOHS3: int
    GPIOHS4: int
    GPIOHS5: int
    GPIOHS6: int
    GPIOHS7: int
    GPIOHS8: int
    GPIOHS9: int
    GPIOHS10: int
    GPIOHS11: int
    GPIOHS12: int
    GPIOHS13: int
    GPIOHS14: int
    GPIOHS15: int
    IN: int
    OUT: int
    PULL_NONE: int
    PULL_DOWN: int
    PULL_UP: int
    IRQ_RISING: int
    IRQ_FALLING: int
    IRQ_BOTH: int
    def __init__(self, ID: int, MODE: int, PULL: int = ..., VALUE: int = ...) -> None: ...
    def value(self, val: int = ...) -> int: ...
    def irq(self, callback: Any, trigger: int, wake: int = ..., priority: int = ...) -> None: ...
    def disirq(self) -> None: ...

class FPIOA:
    def set_function(self, pin: int, func: int) -> None: ...
    def get_Pin_num(self, func: int) -> int: ...
    def help(self, func: int = ...) -> None: ...
    def __getattr__(self, name: str) -> int: ...

class freq:
    @staticmethod
    def get_cpu() -> int: ...
    @staticmethod
    def get_kpu() -> int: ...
    @staticmethod
    def set(cpu: int = ..., kpu: int = ..., pll1: int = ..., pll2: int = ...) -> None: ...

def __getattr__(name: str) -> Any: ...
