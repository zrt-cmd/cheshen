"""矩形四边闭环探索路径规划：从领区角点 + 尺寸 + 起始朝向生成 4 段边。

物品领取区为 1.8m(长) × 1.35m(宽) 矩形，物品可贴任意一面墙（距墙 0.3m 内）。
探索路径 = 沿矩形外沿绕一圈（北→东→南→西），每段为一条边的直线 waypoint。
"""


def plan_rect_polygon(origin_x, origin_y, length, width, start_yaw=0.0):
    """生成矩形四角坐标（map 系），从起点沿 start_yaw 向量的方向延伸为『长边』。

    约定：
      - angle 0 = +x（北墙方向）。若 start_yaw 非 0，整个矩形绕原点旋转该角。
      - 北墙(第一条长边)沿 +x 方向，长 `length`，最远点 = origin + length*(cos,sin)。
      - 东墙沿 +y 方向，宽 `width`。
      - 南墙反向沿 -x，西墙反向沿 -y。

    返回顺时针 4 个角点（含 origin）：[p0(=origin), p1, p2, p3(=西墙段终点)]。
    """
    import math
    c = math.cos(start_yaw)
    s = math.sin(start_yaw)
    o = (origin_x, origin_y)
    # 局部坐标（未旋转），origin 为西南角
    p0 = o
    p1 = (origin_x + length * c, origin_y + length * s)          # 沿长边到东北角
    p2 = (origin_x + (length * c - width * s),
          origin_y + (length * s + width * c))                # 东墙到西北角
    p3 = (origin_x - width * s, origin_y + width * c)        # 西墙到西南角结束
    return [p0, p1, p2, p3]


def four_edges(poly):
    """把 4 角点转成 4 条边（每条边 (from, to)，沿外沿一圈闭合）。

    poly: [p0,p1,p2,p3]（顺时针）。返回 [(p0,p1),(p1,p2),(p2,p3),(p3,p0)]。
    """
    return [(poly[i], poly[(i + 1) % 4]) for i in range(4)]


def reverse_edges(edges):
    """反向绕（loops_reverse=true 时，一圈未找齐反向重扫）。"""
    rev = edges[::-1]
    # 反转每条边的起终点，保持闭合连续
    return [(b, a) for a, b in rev]