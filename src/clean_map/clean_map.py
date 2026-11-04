#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
clean_map.py — 去除 PGM 占据栅格地图中的孤立噪点

通过连通域分析，把像素数 <= 阈值的障碍物连通块置为空闲(254)，
用于清理建图时产生的散点噪声。支持阈值参数、自动备份、可重复运行。

用法（直接在 ~/auto_driving 下复制即可运行）:
    # 1) 先预览：只统计会删多少，不改文件
    python3 clean_map.py --min-size 25 --dry-run

    # 2) 确认后正式删除噪点（默认地图 /home/nvidia/auto_driving/map.pgm）
    python3 clean_map.py --min-size 25

    # 3) 显式指定地图路径（换成你自己的 .pgm）
    python3 clean_map.py /home/nvidia/auto_driving/map.pgm --min-size 25

    # 4) 用 4 邻域连通（默认 8 邻域）
    python3 clean_map.py --connectivity 4

说明:
    - 不写路径时默认处理 /home/nvidia/auto_driving/map.pgm
    - 只改 .pgm 栅格数据，不动 .yaml（origin/resolution 不变，坐标无需重调）
    - 备份规则: 若 <file>.bak 不存在则备份为 <file>.bak，否则备份为带时间戳的文件

恢复地图:
    只要本次运行删除了噪点，就会先把原文件完整备份为 <file>.bak，
    若 <file>.bak 已存在则备份为 <file>.<时间戳>.bak（如 map.pgm.20261027_135542.bak）。
    备份是原文件的逐字节副本，恢复时用备份覆盖当前 .pgm 即可:

        cd /home/nvidia/auto_driving

        # (可选) 先保留清理后的版本，方便对比
        cp map.pgm map.pgm.cleaned

        # 用备份覆盖，恢复原始地图
        cp map.pgm.20261027_135542.bak map.pgm

        # 验证内容是否与备份一致（无输出即表示成功）
        cmp map.pgm map.pgm.20261027_135542.bak && echo "恢复成功"

    注意:
        - .yaml 无需恢复（脚本从不修改它）
        - 有多个 .bak 时按时间戳选择要回到的版本
        - 恢复后若想留档，可把 .bak 改名，否则下次运行会因
          map.pgm.bak 不存在而新建一个 map.pgm.bak
"""
import argparse
import os
import sys
import time

import numpy as np
from scipy import ndimage

FREE = 254       # PGM 中表示空闲（配合 map.yaml 的 negate/occupied_thresh 使用）
OBSTACLE = 0     # 障碍物像素值

# ---------------- 全局配置 ----------------
# 当前处理的 PGM 地图路径（默认值，可被命令行参数覆盖）
MAP_PATH = '/home/nvidia/auto_driving/map.pgm'
# 本次运行使用的备份文件路径，未备份时为 None（恢复地图时就是它）
BACKUP_PATH = None


def parse_pgm_header(data):
    """解析 P5 格式 PGM 头，返回 (像素数据偏移, 宽, 高, maxval)。"""
    assert data[:2] == b'P5', '仅支持 P5 (binary graymap) 格式'
    i = 2
    vals = []
    while len(vals) < 3:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':          # 跳过注释行
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        s = i
        while not data[i:i + 1].isspace():
            i += 1
        vals.append(int(data[s:i]))
    i += 1  # 跳过 maxval 之后的单个空白符
    w, h, maxv = vals
    return i, w, h, maxv


def main():
    global MAP_PATH, BACKUP_PATH

    ap = argparse.ArgumentParser(description='去除 PGM 地图孤立噪点')
    ap.add_argument('pgm', nargs='?', default=MAP_PATH,
                    help='PGM 地图路径（默认 /home/nvidia/auto_driving/map.pgm）')
    ap.add_argument('--min-size', type=int, default=25,
                    help='连通块像素数 <= 该阈值视为噪点删除 (默认 25)')
    ap.add_argument('--connectivity', type=int, default=8, choices=(4, 8),
                    help='连通性: 4 或 8 邻域 (默认 8)')
    ap.add_argument('--dry-run', action='store_true',
                    help='只统计，不写文件')
    args = ap.parse_args()

    # 统一用全局变量保存地图路径（绝对路径）
    MAP_PATH = os.path.abspath(args.pgm)
    if not os.path.isfile(MAP_PATH):
        print(f'[错误] 文件不存在: {MAP_PATH}')
        print('提示: 不写路径时默认用 /home/nvidia/auto_driving/map.pgm，'
              '也可显式传入真实路径，例如:')
        print('      python3 clean_map.py /home/nvidia/auto_driving/map.pgm --min-size 120')
        sys.exit(1)

    with open(MAP_PATH, 'rb') as f:
        raw = f.read()

    off, w, h, maxv = parse_pgm_header(raw)
    pixels = np.frombuffer(raw[off:off + w * h], dtype=np.uint8).copy().reshape(h, w)

    occ = (pixels == OBSTACLE)
    if args.connectivity == 8:
        struct = np.ones((3, 3), dtype=np.uint8)
    else:
        struct = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)

    lab, n = ndimage.label(occ, structure=struct)
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0                       # 背景标签不计
    remove = sizes <= args.min_size
    remove[0] = False
    mask = remove[lab]

    n_remove = int(remove.sum())
    n_px = int(mask.sum())
    print(f'文件: {MAP_PATH}')
    print(f'尺寸: {w} x {h}  障碍像素: {int(occ.sum())}  连通块: {n}')
    print(f'阈值: 连通块 <= {args.min_size} 像素视为噪点')
    print(f'将删除 {n_remove} 个连通块, 共 {n_px} 个像素')

    if args.dry_run:
        print('[dry-run] 未修改文件')
        return

    if n_px == 0:
        print('没有需要删除的噪点，文件不变')
        return

    # 自动备份原文件
    backup = f'{MAP_PATH}.bak'
    if os.path.exists(backup):
        backup = f'{MAP_PATH}.{time.strftime("%Y%m%d_%H%M%S")}.bak'
    BACKUP_PATH = backup          # 记录备份路径，便于恢复

    # 完整备份原文件；恢复方法: cp <backup> <path>
    #   例: cp map.pgm.20261027_135542.bak map.pgm
    with open(MAP_PATH, 'rb') as f, open(backup, 'wb') as g:
        g.write(f.read())
    print(f'已备份原文件 -> {backup}')
    print(f'如需恢复地图，请执行: cp {backup} {MAP_PATH}')

    pixels[mask] = FREE

    tmp = MAP_PATH + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(f'P5\n{w} {h}\n{maxv}\n'.encode())
        f.write(pixels.tobytes())
    os.replace(tmp, MAP_PATH)
    print(f'已覆盖 {MAP_PATH} (剩余障碍像素 {int((pixels == OBSTACLE).sum())})')


if __name__ == '__main__':
    main()