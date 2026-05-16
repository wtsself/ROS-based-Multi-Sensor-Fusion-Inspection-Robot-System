#!/usr/bin/env python3
"""
生成一张简单的室内巡检场景占据栅格地图 (.pgm + .yaml)

场景设计 (20m × 20m, 分辨率 0.05m/pixel → 400×400 像素):
  - 外围墙壁
  - 一条横向走廊 (y: 中心附近)
  - 走廊两侧各有三个房间，门朝走廊
  - 右下角有一个较大的设备间
  - 走廊中段有一个柱子/障碍物
  - 左上角房间内有桌子（模拟设备巡检点）

地图值含义（PGM 灰度 → ROS costmap）:
  0   = 黑色 = 障碍物/墙壁 (Lethal)
  254 = 白色 = 自由空间 (Free)
  205 = 灰色 = 未知区域
"""

import struct
import os
import sys

MAP_DIR = os.path.expanduser("~/catkin_ws/src/wpr_simulation/maps")
RESOLUTION = 0.05   # 米/像素
WIDTH_PX  = 400     # 20m
HEIGHT_PX = 400     # 20m

# 颜色常量
FREE  = 254
WALL  = 0
UNKNOWN = 205


def draw_rect(grid, x, y, w, h, value):
    """以 (x,y) 为左上角，填充 w×h 矩形"""
    for i in range(y, min(y + h, HEIGHT_PX)):
        for j in range(x, min(x + w, WIDTH_PX)):
            if 0 <= i < HEIGHT_PX and 0 <= j < WIDTH_PX:
                grid[i][j] = value


def draw_line_h(grid, y, x1, x2, value):
    """水平线"""
    for x in range(min(x1, x2), max(x1, x2) + 1):
        if 0 <= y < HEIGHT_PX and 0 <= x < WIDTH_PX:
            grid[y][x] = value


def draw_line_v(grid, x, y1, y2, value):
    """竖直线"""
    for y in range(min(y1, y2), max(y1, y2) + 1):
        if 0 <= y < HEIGHT_PX and 0 <= x < WIDTH_PX:
            grid[y][x] = value


def build_map():
    # 初始化为未知区域
    grid = [[UNKNOWN for _ in range(WIDTH_PX)] for _ in range(HEIGHT_PX)]

    # === 1. 全部填充为自由空间 ===
    draw_rect(grid, 0, 0, WIDTH_PX, HEIGHT_PX, FREE)

    # === 2. 外围墙壁 (厚度 6px ≈ 0.3m) ===
    wall_t = 6
    draw_rect(grid, 0, 0, WIDTH_PX, wall_t, WALL)              # 上
    draw_rect(grid, 0, HEIGHT_PX - wall_t, WIDTH_PX, wall_t, WALL)  # 下
    draw_rect(grid, 0, 0, wall_t, HEIGHT_PX, WALL)             # 左
    draw_rect(grid, WIDTH_PX - wall_t, 0, wall_t, HEIGHT_PX, WALL) # 右

    # === 3. 横向走廊区域 (两条水平墙分隔) ===
    corridor_center = 200
    corridor_half = 30   # 走廊半宽 ≈ 1.5m
    upper_wall_y = corridor_center - corridor_half
    lower_wall_y = corridor_center + corridor_half

    # 上走廊墙 (中间断开留门洞)
    draw_line_h(grid, upper_wall_y, 6, WIDTH_PX - 6, WALL)
    # 下走廊墙 (中间断开留门洞)
    draw_line_h(grid, lower_wall_y, 6, WIDTH_PX - 6, WALL)

    # === 4. 上方三个房间 ===
    # 上墙 = 6, 下墙(走廊上) = upper_wall_y, 房间高度 = upper_wall_y - 6
    room_top = 6
    room_bottom_u = upper_wall_y

    # 竖墙位置
    v_div1 = WIDTH_PX // 3       # ~133
    v_div2 = 2 * WIDTH_PX // 3   # ~266

    # 房间之间的竖墙
    draw_line_v(grid, v_div1, room_top, room_bottom_u, WALL)
    draw_line_v(grid, v_div2, room_top, room_bottom_u, WALL)

    # 每个房间的门洞 (朝走廊, 宽约 20px = 1m)
    door_width = 20
    door_positions_u = [v_div1//2 - door_width//2,        # 左上房间门 (x≈56)
                        v_div1 + (v_div2-v_div1)//2 - door_width//2,  # 中上房间门 (x≈190)
                        v_div2 + (WIDTH_PX-v_div2)//2 - door_width//2] # 右上房间门 (x≈323)

    for dx in door_positions_u:
        draw_line_h(grid, upper_wall_y, dx, dx + door_width, FREE)  # 开门洞

    # === 5. 下方三个房间 ===
    room_top_l = lower_wall_y
    room_bottom = HEIGHT_PX - 6

    # 房间之间的竖墙
    draw_line_v(grid, v_div1, room_top_l, room_bottom, WALL)
    draw_line_v(grid, v_div2, room_top_l, room_bottom, WALL)

    # 门洞
    door_positions_l = [v_div1//2 - door_width//2,
                        v_div1 + (v_div2-v_div1)//2 - door_width//2,
                        v_div2 + (WIDTH_PX-v_div2)//2 - door_width//2]

    for dx in door_positions_l:
        draw_line_h(grid, lower_wall_y, dx, dx + door_width, FREE)

    # === 6. 右下角设备间 ===
    # 在右下房间内再隔出一个小设备间
    equip_x1 = v_div2 + 20
    equip_x2 = WIDTH_PX - 6 - 20
    equip_y1 = room_top_l + 40
    equip_y2 = room_bottom - 10

    # 设备间墙壁 (上面/左面，缺口为门)
    draw_line_h(grid, equip_y1, equip_x1, equip_x2, WALL)
    draw_line_v(grid, equip_x1, equip_y1, equip_y2, WALL)
    # 设备间内的设备 (两个大方块代表机柜)
    rack_w, rack_h = 24, 30
    # 机柜1
    draw_rect(grid, equip_x1 + 40, equip_y1 + 15, rack_w, rack_h, WALL)
    # 机柜2
    draw_rect(grid, equip_x1 + 80, equip_y1 + 15, rack_w, rack_h, WALL)

    # === 7. 走廊中间柱子/障碍物 ===
    pillar_size = 10
    pillar_x = WIDTH_PX // 2 - pillar_size // 2
    pillar_y = corridor_center - pillar_size // 2
    draw_rect(grid, pillar_x, pillar_y, pillar_size, pillar_size, WALL)

    # === 8. 左上房间内的桌子/设备 ===
    table_w, table_h = 30, 20
    table_x = v_div1 // 2 - table_w // 2  # ~51
    table_y = room_top + 30
    draw_rect(grid, table_x, table_y, table_w, table_h, WALL)

    # === 9. 左下房间内障碍物 ===
    box_w, box_h = 16, 16
    draw_rect(grid, v_div1//2 - box_w//2, room_top_l + 50, box_w, box_h, WALL)
    draw_rect(grid, v_div1//2 - box_w//2, room_top_l + 120, box_w, box_h, WALL)

    return grid


def write_pgm(grid, filepath):
    """以 P5 二进制格式写入 PGM"""
    with open(filepath, 'wb') as f:
        f.write(f"P5\n{WIDTH_PX} {HEIGHT_PX}\n255\n".encode())
        for row in grid:
            f.write(struct.pack('B' * WIDTH_PX, *row))


def write_yaml(filepath, image_name):
    """写入 YAML 元数据文件"""
    origin_x = -WIDTH_PX * RESOLUTION / 2.0   # 居中地图
    origin_y = -HEIGHT_PX * RESOLUTION / 2.0
    yaml_content = f"""image: {image_name}
resolution: {RESOLUTION}
origin: [{origin_x:.2f}, {origin_y:.2f}, 0.00]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""
    with open(filepath, 'w') as f:
        f.write(yaml_content)


def main():
    os.makedirs(MAP_DIR, exist_ok=True)

    grid = build_map()

    # 保存自定义场景地图
    custom_pgm = os.path.join(MAP_DIR, "simple_office.pgm")
    custom_yaml = os.path.join(MAP_DIR, "simple_office.yaml")
    write_pgm(grid, custom_pgm)
    write_yaml(custom_yaml, "simple_office.pgm")

    # 同时保存为 slam_simple (替换默认，供导航使用)
    slam_pgm = os.path.join(MAP_DIR, "slam_simple.pgm")
    slam_yaml = os.path.join(MAP_DIR, "slam_simple.yaml")
    # 备份旧文件（如果存在且不是同一张图）
    for f in [slam_pgm, slam_yaml]:
        if os.path.exists(f):
            bak = f + ".bak"
            os.rename(f, bak)
            print(f"备份: {f} -> {bak}")
    write_pgm(grid, slam_pgm)
    write_yaml(slam_yaml, "slam_simple.pgm")

    print(f"地图已生成:")
    print(f"  自定义: {custom_pgm}, {custom_yaml}")
    print(f"  默认:   {slam_pgm}, {slam_yaml}")
    print(f"尺寸: {WIDTH_PX}×{HEIGHT_PX} px ({WIDTH_PX*RESOLUTION:.0f}×{HEIGHT_PX*RESOLUTION:.0f} m)")


if __name__ == "__main__":
    main()