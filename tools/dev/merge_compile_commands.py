#!/usr/bin/env python3
"""合并 catkin build 为各个 package 生成的 compile_commands.json。"""

from __future__ import annotations

import json
from pathlib import Path


def main() -> int:
    workspace = Path(__file__).resolve().parents[2]
    build_dir = workspace / "build"
    output_path = workspace / "compile_commands.json"

    commands = []
    seen = set()
    for path in sorted(build_dir.glob("*/compile_commands.json")):
        try:
            entries = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError) as error:
            raise SystemExit(f"读取 {path} 失败: {error}") from error

        for entry in entries:
            key = (entry.get("directory"), entry.get("file"), entry.get("command"))
            if key in seen:
                continue
            seen.add(key)
            commands.append(entry)

    output_path.write_text(json.dumps(commands, indent=2, ensure_ascii=False) + "\n")
    print(f"写入 {output_path}，共 {len(commands)} 条编译命令。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
