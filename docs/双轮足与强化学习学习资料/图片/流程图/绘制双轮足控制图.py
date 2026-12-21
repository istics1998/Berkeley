"""生成第一篇控制架构的 SVG / PNG。运行本文件即可重新绘制。"""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib.font_manager import FontProperties

font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['svg.fonttype'] = 'path'
fig, ax = plt.subplots(figsize=(10.4, 12.2), dpi=150)
fig.patch.set_facecolor('#ffffff')
ax.set(xlim=(0, 1040), ylim=(1220, 0))
ax.axis('off')
fig.subplots_adjust(left=0, right=1, top=1, bottom=0)


def text(x, y, value, size=13, color='#243449', weight='normal'):
    ax.text(x, y, value, ha='center', va='center', fontsize=size,
            color=color, fontproperties=font, fontweight=weight, linespacing=1.6)


def box(x, y, w, h, title, detail='', fill='#eef4ff', stroke='#a2b9dc'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=12',
                              linewidth=1.2, edgecolor=stroke, facecolor=fill, zorder=2))
    if detail:
        text(x+w/2, y+h*0.32, title, 15, weight='bold')
        text(x+w/2, y+h*0.68, detail, 12)
    else:
        text(x+w/2, y+h/2, title, 14, weight='bold')


def line(points, dashed=False, arrow=True):
    xs, ys = zip(*points)
    color = '#8797ad' if dashed else '#526b8c'
    ax.plot(xs, ys, color=color, lw=1.6, linestyle=(0, (5, 4)) if dashed else '-', zorder=1)
    if arrow:
        ax.add_patch(FancyArrowPatch(points[-2], points[-1], arrowstyle='-|>',
                                    mutation_scale=13, linewidth=1.6,
                                    color=color, linestyle='-' ,zorder=1))


text(530, 35, 'DM 串联腿底盘 · 正常控制架构', 21, weight='bold')
text(530, 67, '状态与参考 → 两条控制支路 → 力矩映射 → 两类执行接口', 11, '#6b7b90')
box(125, 105, 815, 155, '输入与状态估计',
    '编码器 → 机构正解：L0、φ0；IMU ＋ 轮速 → 六状态 X\n参考：目标速度 → 积分位置 xd；目标腿长 Ld、姿态与航向')
line([(530, 260), (530, 295), (315, 295), (315, 335)])
line([(530, 295), (775, 295), (775, 335)])
box(100, 335, 430, 125, '平衡与位移控制',
    '姿态 LQR：K(L0) ＋ 位移／速度串级 PID\n双腿协调与航向调节')
box(610, 335, 330, 125, '腿长与支撑控制',
    '腿长位置／速度串级 PID\n＋重力前馈 ± Roll 补偿', '#eff8f3', '#a0c4af')
line([(315, 460), (315, 495), (260, 495), (260, 535)])
line([(315, 495), (540, 495), (540, 535)])
line([(775, 460), (775, 495), (830, 495), (830, 535)])
box(150, 535, 220, 70, '轮毂力矩 T')
box(430, 535, 220, 70, '等效腿力矩 Tp')
box(720, 535, 220, 70, '支撑力 F', fill='#eff8f3', stroke='#a0c4af')
line([(540, 605), (540, 685), (590, 685)])
line([(830, 605), (830, 640)])
box(590, 640, 350, 110, 'VMC 力映射',
    '[Tp, F] → [T1, T4]\n雅可比由机构几何确定', '#eff8f3', '#a0c4af')
line([(260, 605), (260, 830)])
line([(775, 750), (775, 830)])
box(100, 830, 330, 120, '轮毂执行通道',
    '方向换算与限幅\nT → 电流 → DJI 接口', '#fff7e6', '#d5be8e')
box(610, 830, 330, 120, '关节执行通道',
    '方向换算与限幅\nMIT 力矩前馈：Kp = Kd = 0', '#fff7e6', '#d5be8e')
line([(265, 950), (265, 1000), (425, 1000), (425, 1045)])
line([(775, 950), (775, 1000), (635, 1000), (635, 1045)])
box(330, 1045, 400, 85, '机器人运动与传感器反馈', fill='#f0f2f5', stroke='#b1bbc9')
line([(330, 1087), (55, 1087), (55, 182), (125, 182)], dashed=True)
# Keep the only return path outside the signal-processing blocks.
ax.text(28, 650, '传感器反馈', rotation=90, ha='center', va='center',
        fontsize=11, fontproperties=font, color='#7b8a9f')
text(530, 1173, '蓝：平衡支路    绿：支撑力与映射    黄：执行接口    虚线：反馈回路', 10, '#6b7b90')

out=Path(__file__).resolve().parent
for ext in ('svg', 'png'):
    fig.savefig(out / ('01_双轮足控制闭环.'+ext), facecolor='white')
plt.close(fig)
