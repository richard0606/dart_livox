"""voxel_cluster 单元测试（只依赖 numpy，不需要 ROS 2）。

运行：cd src/lidar_sector_tools && python3 -m pytest test/test_voxel_cluster.py -q
"""
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from lidar_sector_tools.voxel_cluster import (  # noqa: E402
    codes_in_sorted, connected_components, insert_sorted, largest_component, pack_codes,
    unique_voxels, unpack_codes)

RNG = np.random.default_rng(0)


def test_pack_unpack_roundtrip():
    vox = RNG.integers(-1000, 1000, size=(5000, 3)).astype(np.int64)
    assert np.array_equal(unpack_codes(pack_codes(vox)), vox)
    assert len(np.unique(pack_codes(vox))) == len(np.unique(vox, axis=0))
    with pytest.raises(ValueError):
        pack_codes(np.array([[1 << 21, 0, 0]], dtype=np.int64))


def test_codes_in_sorted_matches_isin():
    bg = np.unique(RNG.integers(0, 3_000_000, size=200_000).astype(np.int64))
    codes = RNG.integers(-10, 3_000_010, size=20_000).astype(np.int64)
    assert np.array_equal(codes_in_sorted(codes, bg), np.isin(codes, bg))
    assert not codes_in_sorted(codes, np.zeros(0, np.int64)).any()
    assert codes_in_sorted(np.zeros(0, np.int64), bg).shape == (0,)


def test_insert_sorted_keeps_sorted_unique():
    bg = insert_sorted(np.array([1, 5, 9], dtype=np.int64), np.array([9, 3, 7, 3], dtype=np.int64))
    assert bg.tolist() == [1, 3, 5, 7, 9]
    assert insert_sorted(np.zeros(0, np.int64), np.array([2, 1])).tolist() == [1, 2]
    big = np.unique(RNG.integers(0, 3_000_000, size=3_000_000).astype(np.int64))
    t0 = time.perf_counter()
    big2 = insert_sorted(big, np.array([-5, -4, -3], dtype=np.int64))
    dt = time.perf_counter() - t0
    assert np.all(np.diff(big2) > 0) and len(big2) == len(big) + 3
    assert dt < 1.0, f'3M 体素背景插入耗时 {dt:.2f}s，超过 1s'


def test_codes_in_sorted_is_fast_on_large_background():
    """L-01 的核心：背景几百万元素时逐帧查询必须是二分而不是 np.isin 的整体排序。"""
    bg = np.unique(RNG.integers(0, 3_000_000, size=3_000_000).astype(np.int64))
    codes = RNG.integers(0, 3_000_000, size=20_000).astype(np.int64)
    t0 = time.perf_counter()
    codes_in_sorted(codes, bg)
    dt = time.perf_counter() - t0
    assert dt < 0.1, f'20k 点 vs 3M 背景 binary search took {dt:.3f}s'


def test_connected_components_26_neighbourhood():
    # 对角相接的体素算连通（26 邻域），隔一个格子的不连通
    vox = np.array([[0, 0, 0], [1, 1, 1], [3, 3, 3]], dtype=np.int64)
    labels, n = connected_components(vox)
    assert n == 2 and labels[0] == labels[1] and labels[2] != labels[0]
    # 两个相距 3m 的高斯团 + 一个贴着 A 的小团：A 与小团可能连成一体，B 必须独立
    pts = np.vstack([RNG.normal(0, 0.3, (400, 3)), RNG.normal([3, 0, 0], 0.3, (300, 3)),
                     RNG.normal([1.2, 1.2, 0], 0.05, (50, 3))])
    codes, _, inv = unique_voxels(pts, 0.4)
    labels, n = connected_components(unpack_codes(codes))
    assert n >= 2
    assert len(np.unique(labels[inv[400:700]])) == 1 and labels[inv[0]] != labels[inv[400]]


def test_largest_component_select_and_geometry():
    pts = np.vstack([RNG.normal(0, 0.3, (400, 3)), RNG.normal([3, 0, 0], 0.3, (300, 3)),
                     RNG.normal([1.2, 1.2, 0], 0.05, (50, 3))])
    codes, counts, inv = unique_voxels(pts, 0.4)
    vox = unpack_codes(codes)
    member, info = largest_component(vox, counts, min_points=2, select='densest', voxel=0.4)
    assert info['points'] >= 300 and member.sum() >= 1
    # 质心 = 分量内体素中心按点数加权
    expect = np.average((vox[member] + 0.5) * 0.4, axis=0, weights=counts[member])
    assert np.allclose(info['centroid'], expect)
    assert info['bbox_diag'] >= 0.4
    _, info_near = largest_component(vox, counts, min_points=2, select='nearest', voxel=0.4)
    assert np.linalg.norm(info_near['centroid']) <= np.linalg.norm(info['centroid']) + 1e-9
    assert largest_component(vox, counts, min_points=10_000, voxel=0.4) is None


def test_realistic_frame_performance():
    dense = RNG.normal([0, 0, 10], [6, 6, 3], size=(20_000, 3))
    t0 = time.perf_counter()
    codes, counts, _ = unique_voxels(dense, 0.3)
    largest_component(unpack_codes(codes), counts, min_points=2, voxel=0.3)
    dt = time.perf_counter() - t0
    assert dt < 0.5, f'20k 点稠密帧聚类耗时 {dt:.2f}s'
