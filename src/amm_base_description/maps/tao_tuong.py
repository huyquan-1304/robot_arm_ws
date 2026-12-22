"""Sinh worlds/amm_tuong.sdf va maps/amm_tuong.pgm/.yaml tu CUNG mot mo ta hinh hoc (22/12/2026)."""
import math, sys
from pathlib import Path
import numpy as np, cv2

pkg = Path(sys.argv[1])
H = 0.5   # chieu cao tuong
# (ten, cx, cy, sx, sy) hop; (ten, cx, cy, r) tru
TUONG = [('bac', 0.0, 2.45, 3.8, 0.1), ('nam', 0.0, -2.45, 3.8, 0.1),
         ('dong', 1.85, 0.0, 0.1, 5.0), ('tay', -1.85, 0.0, 0.1, 5.0),
         ('vach_giua', 0.0, 0.6, 0.1, 3.6)]           # vach giua: tu tuong tren (y 2.4) xuong y -1.2
HOP = [('tu', 1.55, 0.3, 0.4, 0.8, '0.45 0.45 0.5')]  # tu sat tuong phai: AMCL khong nham trai / phai
TRU = [('cot', -1.5, -0.2, 0.12, '0.3 0.3 0.6')]

head = (pkg / 'worlds' / 'amm_room.sdf').read_text()
i0 = head.index('<world name="amm_world">')
i1 = head.index('    <!-- 4 buc tuong')
hdr = head[:head.index('<!--')] + """<!--
  amm_tuong.sdf - Phong 3.6 x 4.8 m co VACH GIUA (22/12/2026), theo hinh nguoi dung ve: vach x = 0 noi tu tuong
  tren xuong y = -1.2, chua loi di o day rong 1.2 m. Ben phai (A) di sang ben trai (B) phai vong qua dau vach.
  Vat can sau vach (ben trai) KHONG thay duoc tu ben phai: xe chi thay khi vong qua dau vach.
  Ban do khop: maps/amm_tuong.yaml (sinh cung luc tu tao_tuong.py, khong can quet SLAM).
  Xuat phat: gazebo.launch.py world:=amm_tuong x:=0.9 y:=1.7 yaw:=-90
  Vat can di doi: ghe_1, ghe_2 (ghe), vach_chan (tam chan 1.3 m) - ban dau o ngoai phong.
    sim_ghe.py dat ghe_1 -0.9 -1.5 0     ghe sau dau vach, ben trai (chan mot phan)
    sim_ghe.py vach -0.3 -1.8 90         tam chan bit kin loi di o day (khong con duong)
    sim_ghe.py vang                      don het
-->
""" + head[head.index('-->') + 4:i0] + head[i0:i1]

def box(name, cx, cy, sx, sy, color='0.3 0.3 0.3', h=H):
    return (f'    <model name="{name}"><static>true</static><pose>{cx} {cy} 0 0 0 0</pose><link name="link">'
            f'<collision name="c"><pose>0 0 {h/2} 0 0 0</pose><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>'
            f'<visual name="v"><pose>0 0 {h/2} 0 0 0</pose><geometry><box><size>{sx} {sy} {h}</size></box></geometry>'
            f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual></link></model>\n')

def cyl(name, cx, cy, r, color, h=H):
    return (f'    <model name="{name}"><static>true</static><pose>{cx} {cy} 0 0 0 0</pose><link name="link">'
            f'<collision name="c"><pose>0 0 {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>'
            f'<visual name="v"><pose>0 0 {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
            f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual></link></model>\n')

body = '    <!-- Tuong bao va vach giua, cao 0.5 m -->\n'
for t in TUONG:
    body += box(*t)
body += '    <!-- Vat lech de AMCL khong nham hai nua doi xung -->\n'
for n, cx, cy, sx, sy, c in HOP:
    body += box(n, cx, cy, sx, sy, c)
for n, cx, cy, r, c in TRU:
    body += cyl(n, cx, cy, r, c)
# Ghe va tam chan di doi: o ngoai phong (sim_ghe.py dat vao)
ghe = (pkg / 'worlds' / 'amm_ghe.sdf').read_text()
for n, (gx, gy) in (('ghe_1', (10, 10)), ('ghe_2', (10, 11))):
    a = ghe.index(f'    <model name="{n}">'); b = ghe.index('    </model>', a) + len('    </model>\n')
    m = ghe[a:b]
    m = m.replace(m[m.index('<pose>'):m.index('</pose>') + 7], f'<pose>{gx} {gy} 0 0 0 0</pose>', 1)
    body += m
body += box('vach_chan', 10, 12, 1.3, 0.05, '0.2 0.4 0.8')
world = hdr + body + '\n  </world>\n</sdf>\n'
(pkg / 'worlds' / 'amm_tuong.sdf').write_text(world)

# Ban do: 5 cm, goc (-2.0, -2.6), 4.0 x 5.2 m
res, ox, oy, W, Hh = 0.05, -2.0, -2.6, 80, 104
img = np.full((Hh, W), 205, np.uint8)
xs = ox + (np.arange(W) + 0.5) * res
ys = oy + (np.arange(Hh) + 0.5) * res
X, Y = np.meshgrid(xs, ys[::-1])        # hang 0 = y lon nhat (pgm)
trong = (np.abs(X) < 1.8) & (np.abs(Y) < 2.4)
img[trong] = 254
chiem = np.zeros_like(trong)
for _, cx, cy, sx, sy in TUONG:
    chiem |= (np.abs(X - cx) <= sx / 2) & (np.abs(Y - cy) <= sy / 2)
for _, cx, cy, sx, sy, _ in HOP:
    chiem |= (np.abs(X - cx) <= sx / 2) & (np.abs(Y - cy) <= sy / 2)
for _, cx, cy, r, _ in TRU:
    chiem |= np.hypot(X - cx, Y - cy) <= r
img[chiem] = 0
(pkg / 'maps').mkdir(exist_ok=True)
cv2.imwrite(str(pkg / 'maps' / 'amm_tuong.pgm'), img)
(pkg / 'maps' / 'amm_tuong.yaml').write_text(
    '# Sinh tu hinh hoc worlds/amm_tuong.sdf (22/12/2026), khong quet SLAM. Chi co tuong, vach giua, tu, cot.\n'
    'image: amm_tuong.pgm\nmode: trinary\nresolution: 0.05\norigin: [-2.0, -2.6, 0.0]\nnegate: 0\n'
    'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
print('ok', img.shape, int(chiem.sum()), 'o chiem')
cv2.imwrite('/home/claude/gen/xem.png', cv2.resize(img, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST))
