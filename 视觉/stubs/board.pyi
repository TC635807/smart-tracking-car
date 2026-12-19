"""CanMV / MaixPy board_info 模块类型存根。"""
from typing import Any

class _BoardInfo:
    def __getattr__(self, name: str) -> Any: ...

board_info: _BoardInfo
