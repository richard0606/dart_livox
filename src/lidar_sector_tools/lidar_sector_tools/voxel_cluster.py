#!/usr/bin/env python3
# 体素连通簇工具（L-03）：被 dart_lidar_targets / sector_range 两个节点共用。
#
# 以前两个节点都只取"一个体素"里的点当目标（inverse == best），目标稍大一点就被切成碎片，
# 质心/最近距离全落在单个 0.15~0.4m 的小格子上。这里改成真正的 26 邻域连通分量：
#   1) 点云 -> 体素下标 -> 打包成 int64 code（避免 Python 里对 tuple 做哈希）
#   2) 以"稠密体素"（点数 >= min_points）为种子，只在稠密体素之间做连通生长
#   3) 返回点数最多的分量（或按 select 指定：nearest/densest）
# 不依赖 scipy：体素数通常 < 2000，26 邻域 BFS 用 dict 查邻居足够快。

import numpy as np

_SHIFT = 21            # 每个轴 21 bit -> ±2^20 个体素（0.25m 体素下 ±260km，绰绰有余)
_OFFSET = 1 << 20
_MASK = (1 << _SHIFT) - 1

# 26 邻域偏移（不含自身），及其在 code 空间里的加法偏移量
_NEIGHBOR_OFFSETS = np.array([(dx, dy, dz)
                              for dx in (-1, 0, 1)
                              for dy in (-1, 0, 1)
                              for dz in (-1, 0, 1)
                              if (dx, dy, dz) != (0, 0, 0)], dtype=np.int64)
_NEIGHBOR_CODE_DELTAS = ((_NEIGHBOR_OFFSETS[:, 0] << (2 * _SHIFT))
                         | (_NEIGHBOR_OFFSETS[:, 1] << _SHIFT)
                         | _NEIGHBOR_OFFSETS[:, 2]).tolist()


def pack_codes(vox):
    """(K,3) int64 体素下标 -> (K,) int64，可逆、可排序、可做 dict key。"""
    v = np.asarray(vox, dtype=np.int64) + _OFFSET
    if np.any(v < 0) or np.any(v >= (1 << _SHIFT)):
        raise ValueError('体素下标超出可编码范围（±2^20）')
    return (v[:, 0] << (2 * _SHIFT)) | (v[:, 1] << _SHIFT) | v[:, 2]


def unpack_codes(codes):
    """pack_codes 的逆操作 -> (K,3) int64。"""
    c = np.asarray(codes, dtype=np.int64)
    return np.stack([(c >> (2 * _SHIFT)) & _MASK, (c >> _SHIFT) & _MASK, c & _MASK], axis=1) - _OFFSET


def voxelize(xyz, voxel):
    """(N,3) 点 -> (vox (N,3) int64, codes (N,) int64)。voxel 单位米。"""
    vox = np.floor(np.asarray(xyz, dtype=np.float64) / max(float(voxel), 1e-3)).astype(np.int64)
    return vox, pack_codes(vox)


def unique_voxels(xyz, voxel):
    """点云去重成体素。返回 (codes, counts, inverse)：
    codes 有序且唯一，counts 为每体素点数，inverse[i] 是第 i 个点所属体素在 codes 里的下标。"""
    _, codes = voxelize(xyz, voxel)
    uniq, inverse, counts = np.unique(codes, return_inverse=True, return_counts=True)
    return uniq, counts, inverse


def codes_in_sorted(codes, sorted_codes):
    """批量判断 codes 里哪些出现在**有序** sorted_codes 里（二分，O(n log m)）。
    比 np.isin 快得多：np.isin 每次都会把几百万的背景数组重新排序。"""
    codes = np.asarray(codes, dtype=np.int64)
    m = len(sorted_codes)
    if m == 0 or len(codes) == 0:
        return np.zeros(len(codes), dtype=bool)
    idx = np.searchsorted(sorted_codes, codes)
    return sorted_codes[np.minimum(idx, m - 1)] == codes


def insert_sorted(sorted_codes, new_codes):
    """把 new_codes 并入有序数组，保持有序且唯一（小批量插入，不整体重排）。"""
    new_codes = np.unique(np.asarray(new_codes, dtype=np.int64))
    new_codes = new_codes[~codes_in_sorted(new_codes, sorted_codes)]
    if len(new_codes) == 0:
        return sorted_codes
    if len(sorted_codes) == 0:
        return new_codes
    return np.insert(sorted_codes, np.searchsorted(sorted_codes, new_codes), new_codes)


def connected_components(vox, seeds=None):
    """26 邻域连通分量。

    vox   : (K,3) int64，**唯一**体素（通常来自 unique_voxels 的 codes 再 unpack）
    seeds : 可选，bool (K,)，只在这些体素之间生长（例如只要稠密体素）
    返回 (labels (K,) int64, 分量数)。同一分量同号；-1 表示不在任何种子分量里。
    """
    vox = np.asarray(vox, dtype=np.int64)
    k = len(vox)
    labels = -np.ones(k, dtype=np.int64)
    if k == 0:
        return labels, 0
    codes = pack_codes(vox).tolist()
    index_of = dict(zip(codes, range(k)))
    allowed = np.ones(k, dtype=bool) if seeds is None else np.asarray(seeds, dtype=bool)
    deltas = _NEIGHBOR_CODE_DELTAS
    label = 0
    for start in range(k):
        if not allowed[start] or labels[start] >= 0:
            continue
        labels[start] = label
        stack = [start]
        while stack:
            cur = stack.pop()
            c = codes[cur]
            for d in deltas:
                j = index_of.get(c + d)
                if j is not None and allowed[j] and labels[j] < 0:
                    labels[j] = label
                    stack.append(j)
        label += 1
    return labels, label


def largest_component(vox, counts, min_points=1, select='densest', origin=(0.0, 0.0, 0.0), voxel=1.0):
    """在一簇唯一体素里找目标分量。

    vox    : (K,3) 唯一体素；counts : (K,) 每体素点数；min_points : 稠密体素门限
    select : 'densest' 点数最多的分量；'nearest' 分量质心离 origin 最近（仅稠密体素参与）
    返回 (member_mask (K,) bool, info)；没有稠密体素返回 None。
      info = {points, centroid (米，体素中心加权), bbox_diag (米)}
    """
    vox = np.asarray(vox, dtype=np.int64)
    counts = np.asarray(counts, dtype=np.int64)
    dense = counts >= max(int(min_points), 1)
    if not np.any(dense):
        return None
    labels, n = connected_components(vox, seeds=dense)
    voxel = float(voxel)
    best, best_score = None, None
    for lab in range(n):
        m = labels == lab
        if select == 'nearest':
            c = (vox[m] + 0.5).mean(axis=0) * voxel
            score = -float(np.linalg.norm(c - np.asarray(origin, dtype=np.float64)))  # 越近越高
        else:
            score = int(counts[m].sum())
        if best_score is None or score > best_score:
            best, best_score = m, score
    m = best
    centers = (vox[m] + 0.5) * voxel
    centroid = np.average(centers, axis=0, weights=counts[m])
    bbox = (vox[m].max(axis=0) - vox[m].min(axis=0) + 1) * voxel
    return m, {
        'points': int(counts[m].sum()),
        'centroid': centroid,
        'bbox_diag': float(np.linalg.norm(bbox)),
    }
