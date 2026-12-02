import math
import os

# Format: (x, y, radius_lengkungan, mode_segmen_berikutnya)
WAYPOINTS = [
    ( 1.58, -1.70, 0.25, 'BLK'),   # 0: Trek lurus bawah diperpendek (arah ke kiri)
    (-0.85, -1.70, 0.25, 'BLK'),   # 1: Sudut kiri bawah
    (-0.85, -0.90, 0.16, 'BLK'),   # 2: S-curve menuju zona white line kiri
    (-1.25, -0.90, 0.16, 'BLK'),   # 3
    (-1.25, -0.50, 0.00, 'WHT'),   # 4: Masuk Zona White Line Kiri (lurus vertikal)
    (-1.25,  1.00, 0.30, 'WHT'),   # 5: 1 tikungan halus 90° ke kanan (r = 30 cm)
    (-0.55,  1.00, 0.00, 'BLK'),   # 6: Keluar Zona White Line Kiri (lurus horizontal)
    (-0.35,  1.00, 0.08, 'BLK'),   # 7: Menuju lembah V tajam
    ( 0.00,  0.55, 0.00, 'DASH'),  # 8: Lembah V tajam -> garis putus-putus
    ( 0.75,  1.35, 0.00, 'BLK'),   # 9: Puncak tajam atas
    ( 1.15,  0.95, 0.08, 'BLK'),   # 10
    ( 1.65,  0.95, 0.18, 'BLK'),   # 11: Sudut kanan atas
    ( 1.65,  0.40, 0.16, 'BLK'),   # 12: Kait kanan
    ( 1.25,  0.40, 0.16, 'BLK'),   # 13
    ( 1.25,  0.80, 0.25, 'BLK'),   # 14: Puncak lengkungan C
    ( 0.45,  0.80, 0.25, 'BLK'),   # 15
    ( 0.45,  0.40, 0.00, 'WHT'),   # 16: Masuk Zona White Line Kanan (lurus dulu)
    ( 0.45,  0.10, 0.15, 'WHT'),   # 17
    ( 1.00,  0.10, 0.15, 'WHT'),   # 18: Vertikal turun di zona kanan
    ( 1.00, -1.08, 0.00, 'BLK'),   # 19: Keluar Zona White Line Kanan
    ( 1.00, -1.42, 0.16, 'BLK'),   # 20: U-turn bawah
    ( 0.55, -1.42, 0.16, 'BLK'),   # 21: Naik melewati persimpangan
    ( 0.55, -0.25, 0.30, 'BLK'),   # 22: 1 putaran melingkar di tengah (atas kanan)
    (-0.50, -0.25, 0.30, 'BLK'),   # 23: Atas kiri lingkaran tengah
    (-0.50, -0.90, 0.28, 'BLK'),   # 24: Bawah kiri -> keluar lurus ke kanan
    ( 0.78, -0.90, 0.00, 'WHT'),   # 25: Masuk Zona White Line Kanan (horizontal)
    ( 1.58, -0.90, 0.22, 'WHT'),   # 26: 1 tikungan halus 90° ke bawah
    ( 1.58, -1.30, 0.00, 'BLK'),   # 27: Keluar Zona White Line Kanan -> tutup loop
]

LINE_W = 0.032
PAD_W = 0.22


def dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def build_segments(waypoints):
    n = len(waypoints)
    corners = []

    for i in range(n):
        p_prev = waypoints[(i - 1) % n]
        p_curr = waypoints[i]
        p_next = waypoints[(i + 1) % n]
        r_req = p_curr[2]

        vx1, vy1 = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
        vx2, vy2 = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
        l1, l2 = math.hypot(vx1, vy1), math.hypot(vx2, vy2)
        u1 = (vx1 / l1, vy1 / l1)
        u2 = (vx2 / l2, vy2 / l2)

        dot = max(-1.0, min(1.0, -u1[0] * u2[0] - u1[1] * u2[1]))
        theta = math.acos(dot)

        if r_req > 1e-4 and 0.05 < theta < math.pi - 0.05:
            d = r_req / math.tan(theta / 2.0)
            d = min(d, 0.45 * l1, 0.45 * l2)
            r = d * math.tan(theta / 2.0)

            t1 = (p_curr[0] - d * u1[0], p_curr[1] - d * u1[1])
            t2 = (p_curr[0] + d * u2[0], p_curr[1] + d * u2[1])

            bx, by = u2[0] - u1[0], u2[1] - u1[1]
            bl = math.hypot(bx, by)
            c_dist = r / math.sin(theta / 2.0)
            cx = p_curr[0] + c_dist * (bx / bl)
            cy = p_curr[1] + c_dist * (by / bl)

            a1 = math.atan2(t1[1] - cy, t1[0] - cx)
            a2 = math.atan2(t2[1] - cy, t2[0] - cx)
            da = (a2 - a1 + math.pi) % (2.0 * math.pi) - math.pi

            steps = max(4, int(abs(da) * r / 0.045))
            arc_pts = [
                (cx + r * math.cos(a1 + da * k / steps),
                 cy + r * math.sin(a1 + da * k / steps))
                for k in range(steps + 1)
            ]
            corners.append((arc_pts, p_prev[3], p_curr[3]))
        else:
            corners.append(([(p_curr[0], p_curr[1])], p_prev[3], p_curr[3]))

    segments = []
    for i in range(n):
        arc_pts, mode_in, mode_out = corners[i]
        arc_mode = 'WHT' if (mode_in == 'WHT' and mode_out == 'WHT') else 'BLK'
        for k in range(len(arc_pts) - 1):
            segments.append((arc_pts[k], arc_pts[k + 1], arc_mode))

        p_start = arc_pts[-1]
        p_end = corners[(i + 1) % n][0][0]
        if dist(p_start, p_end) > 1e-4:
            if mode_out == 'DASH':
                for t0, t1 in [(0.00, 0.22), (0.32, 0.42), (0.52, 1.00)]:
                    a = (p_start[0] + (p_end[0] - p_start[0]) * t0,
                         p_start[1] + (p_end[1] - p_start[1]) * t0)
                    b = (p_start[0] + (p_end[0] - p_start[0]) * t1,
                         p_start[1] + (p_end[1] - p_start[1]) * t1)
                    segments.append((a, b, 'BLK'))
            else:
                segments.append((p_start, p_end, mode_out))

    return segments


def box_visual(name, x, y, z, yaw, lx, ly, lz, rgb):
    return (
        f'        <visual name="{name}">\n'
        f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>\n'
        f'          <geometry><box><size>{lx:.4f} {ly:.4f} {lz:.4f}</size></box></geometry>\n'
        f'          <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>\n'
        f'        </visual>\n'
    )


def cyl_visual(name, x, y, z, radius, lz, rgb):
    return (
        f'        <visual name="{name}">\n'
        f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>\n'
        f'          <geometry><cylinder><radius>{radius:.4f}</radius><length>{lz:.4f}</length></cylinder></geometry>\n'
        f'          <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>\n'
        f'        </visual>\n'
    )


def main():
    segments = build_segments(WAYPOINTS)
    visuals = []
    idx = 0

    for i, (a, b, mode) in enumerate(segments):
        L = dist(a, b)
        if L < 1e-4:
            continue
        mx = 0.5 * (a[0] + b[0])
        my = 0.5 * (a[1] + b[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])

        if mode == 'WHT':
            visuals.append(box_visual(f'pad_{idx}', mx, my, 0.0004, yaw, L, PAD_W, 0.0008, '0.02 0.02 0.02'))
            prev_mode = segments[(i - 1) % len(segments)][2]
            if prev_mode == 'WHT':
                visuals.append(cyl_visual(f'padj_{idx}', a[0], a[1], 0.0004, PAD_W * 0.5, 0.0008, '0.02 0.02 0.02'))
            visuals.append(box_visual(f'wline_{idx}', mx, my, 0.0012, yaw, L + 0.008, LINE_W, 0.0008, '0.98 0.98 0.98'))
        else:
            visuals.append(box_visual(f'bline_{idx}', mx, my, 0.0006, yaw, L + 0.008, LINE_W, 0.0010, '0.02 0.02 0.02'))
        idx += 1

    world_xml = f'''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="line_follower_arena">

    <scene>
      <ambient>0.95 0.95 0.95 1.0</ambient>
      <background>0.82 0.88 0.95 1.0</background>
      <shadows>false</shadows>
    </scene>

    <include>
      <uri>model://sun</uri>
    </include>

    <model name="white_arena_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>12 12</size>
            </plane>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>1.0</mu>
                <mu2>1.0</mu2>
              </ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>12 12</size>
            </plane>
          </geometry>
          <material>
            <ambient>1.0 1.0 1.0 1.0</ambient>
            <diffuse>1.0 1.0 1.0 1.0</diffuse>
            <specular>0.0 0.0 0.0 1.0</specular>
          </material>
        </visual>
      </link>
    </model>

    <model name="complex_line_track">
      <static>true</static>
      <link name="track_link">
{''.join(visuals)}      </link>
    </model>

  </world>
</sdf>
'''
    out_path = os.path.join(os.path.dirname(__file__), 'line_track.world')
    with open(out_path, 'w') as f:
        f.write(world_xml)
    print(f'Berhasil membuat {out_path} dengan {len(visuals)} elemen visual SDF.')


if __name__ == '__main__':
    main()
