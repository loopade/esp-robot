"""把本项目自己的 integration 装进**当前** uni_robot_agent 安装目录。

框架的 integration 注册表没有 entry-point 扫描，只按
``uni_robot_agent.integrations.<name>`` 导入，所以只能落到安装目录里。
这个脚本从 ``rua_integrations/`` 复制过去，不做任何改写；重复执行是幂等的。

    python install_integration.py           # 安装
    python install_integration.py --check    # 只比对，不写
"""
from __future__ import annotations

import argparse
import filecmp
import shutil
from pathlib import Path

import uni_robot_agent

SOURCE = Path(__file__).parent / 'rua_integrations'
TARGET = Path(uni_robot_agent.__file__).parent / 'integrations'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--check', action='store_true')
    args = p.parse_args()
    print('framework %s' % uni_robot_agent.__file__)
    changed = []
    for package in sorted(path for path in SOURCE.iterdir() if path.is_dir()):
        destination = TARGET / package.name
        for source_file in sorted(package.rglob('*.py')):
            relative = source_file.relative_to(package)
            target_file = destination / relative
            if target_file.exists() and filecmp.cmp(source_file, target_file, shallow=False):
                continue
            changed.append((source_file, target_file))
    if not changed:
        print('已是最新；没有要复制的文件')
        return 0
    for source_file, target_file in changed:
        print(('would install  ' if args.check else 'install  ') + str(target_file))
        if not args.check:
            target_file.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source_file, target_file)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
