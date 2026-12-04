"""从 lanelet2 地图算出一条长直道的车道中心线起点与前方目标点。

用法:
    python3 aw_map_pose.py [地图目录]

默认地图目录: ~/ros2/autoware/autoware_data/maps/sample-map-planning

依赖 pyproj。地图坐标系原点取自 <地图目录>/map_config.yaml 的 map_origin；
没有该文件时退回 sample-map-planning 的默认值（MGRS 54SVE 的网格原点）。

输出两行 START / GOAL，坐标是 map 坐标系、朝向是弧度，直接喂给 aw_cli.py。
"""

import math
import os
import sys
import xml.etree.ElementTree as ET

import pyproj

DEFAULT_MAP = os.path.expanduser(
    "~/ros2/autoware/autoware_data/maps/sample-map-planning"
)
FALLBACK_ORIGIN = (35.23808753540768, 139.9009591876285)


def read_origin(map_dir):
    cfg = os.path.join(map_dir, "map_config.yaml")
    if not os.path.exists(cfg):
        print("[warn] 无 map_config.yaml，使用 sample-map-planning 的默认原点", file=sys.stderr)
        return FALLBACK_ORIGIN
    lat = lon = None
    for line in open(cfg):
        s = line.strip()
        if s.startswith("latitude:"):
            lat = float(s.split(":")[1])
        elif s.startswith("longitude:"):
            lon = float(s.split(":")[1])
    if lat is None or lon is None:
        return FALLBACK_ORIGIN
    return lat, lon


def main():
    map_dir = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MAP
    osm = os.path.join(map_dir, "lanelet2_map.osm")
    if not os.path.exists(osm):
        print("找不到 %s" % osm, file=sys.stderr)
        return 1

    origin_lat, origin_lon = read_origin(map_dir)
    proj = pyproj.Proj(proj="utm", zone=54, ellps="WGS84", units="m")
    oe, on = proj(origin_lon, origin_lat)

    def to_map(lat, lon):
        e, n = proj(lon, lat)
        return e - oe, n - on

    root = ET.parse(osm).getroot()
    nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in root.findall("node")}
    ways = {w.get("id"): [nd.get("ref") for nd in w.findall("nd")] for w in root.findall("way")}

    lanes = []
    for r in root.findall("relation"):
        tags = {t.get("k"): t.get("v") for t in r.findall("tag")}
        if tags.get("type") != "lanelet" or tags.get("subtype") not in (None, "road", "lane"):
            continue
        left = right = None
        for m in r.findall("member"):
            if m.get("role") == "left":
                left = ways.get(m.get("ref"))
            elif m.get("role") == "right":
                right = ways.get(m.get("ref"))
        if left and right and len(left) >= 2 and len(right) >= 2:
            lanes.append((r.get("id"), left, right))

    def centerline(left, right):
        la = [to_map(*nodes[i]) for i in left]
        rb = [to_map(*nodes[i]) for i in right]
        # 左右边界点序可能相反，先按首点距离判断是否翻转
        d_same = math.hypot(la[0][0] - rb[0][0], la[0][1] - rb[0][1])
        d_rev = math.hypot(la[0][0] - rb[-1][0], la[0][1] - rb[-1][1])
        if d_rev < d_same:
            rb = list(reversed(rb))
        return [((la[i][0] + rb[i][0]) / 2.0, (la[i][1] + rb[i][1]) / 2.0)
                for i in range(min(len(la), len(rb)))]

    def accum(pts):
        acc = [0.0]
        for i in range(1, len(pts)):
            acc.append(acc[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
        return acc

    def point_at(pts, acc, s):
        for i in range(1, len(acc)):
            if acc[i] >= s:
                seg = acc[i] - acc[i - 1]
                r = 0.0 if seg < 1e-6 else (s - acc[i - 1]) / seg
                x = pts[i - 1][0] + r * (pts[i][0] - pts[i - 1][0])
                y = pts[i - 1][1] + r * (pts[i][1] - pts[i - 1][1])
                return x, y, math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0])
        return None

    best = None
    for lid, left, right in lanes:
        pts = centerline(left, right)
        if len(pts) < 4:
            continue
        acc = accum(pts)
        total = acc[-1]
        if total < 60.0:
            continue
        ref = None
        straight = True
        for i in range(1, len(pts)):
            a = math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0])
            if ref is None:
                ref = a
            elif abs(math.atan2(math.sin(a - ref), math.cos(a - ref))) > 0.06:
                straight = False
                break
        if straight and (best is None or total > best[0]):
            best = (total, lid, pts, acc)

    if best is None:
        print("没找到足够长的直道", file=sys.stderr)
        return 2

    total, lid, pts, acc = best
    s0 = 10.0
    s1 = min(total - 5.0, s0 + 70.0)
    p0 = point_at(pts, acc, s0)
    p1 = point_at(pts, acc, s1)

    print("lane=%s 长度=%.1fm" % (lid, total), file=sys.stderr)
    print("START %s %.3f %.3f %.6f" % (lid, p0[0], p0[1], p0[2]))
    print("GOAL  %s %.3f %.3f %.6f   (前方 %.0fm)" % (lid, p1[0], p1[1], p1[2], s1 - s0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
