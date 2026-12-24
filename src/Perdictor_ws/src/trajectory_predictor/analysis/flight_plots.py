"""从冻结的飞行报告绘制全目标覆盖、误报与网络链路。"""
import argparse
import json

import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import numpy as np

from flight_metrics import OUTPUT, MAIN_SEED
from scene_metrics import ENVIRONMENTS
from scene_view import AMBER, GREEN, BLUE, INK, MUTED, RED, ENV, configure
from perdictor.core.model import SENSOR_STEP_S, HORIZON

NAMES = {"mapping": "建图观测", "depth": "可见性 + 端点", "mobile": "完整移动前端"}
COLORS = {"mapping": AMBER, "depth": BLUE, "mobile": GREEN}
GAP = "#efba7a"
OCCLUDED = "#d3dfe9"


def bars(axis, group: dict):
    """@brief 互斥拆解检出、可见漏检和零回波。
    @param[in,out] axis 共用横轴的百分比画布。
    @param group 当前场地各算法指标。
    """
    for index, tag in enumerate(NAMES):
        data = group[tag]
        slices = [data["matched"], data["miss_by_echo"]["visible"], data["no_echo"]]
        left = 0.
        for count, color in zip(slices, (GREEN, GAP, OCCLUDED)):
            width = 100 * count / data["total"]
            axis.barh(index, width, left=left, height=.57, color=color)
            if width > 5:
                axis.text(left + width / 2, index, f"{width:.1f}", color="white" if color == GREEN else INK,
                          va="center", ha="center", fontsize=10, weight="bold")
            left += width
    axis.set(yticks=range(len(NAMES)), yticklabels=list(NAMES.values()), xlim=(0, 100))
    axis.invert_yaxis()
    axis.set_xticks([])


def benchmark():
    """@brief 每行同一环境，展示感知与未来成功率之间的实际差距。"""
    data = json.loads((OUTPUT / "benchmark.json").read_text())[str(MAIN_SEED)]
    fig, panels = plt.subplots(2, 3, figsize=(15, 7.8), gridspec_kw={"width_ratios": [1.45, .85, 1.15]})
    fig.subplots_adjust(left=.112, right=.975, top=.775, bottom=.115, hspace=.67, wspace=.25)
    fig.text(.04, .923, "移动视点下，有多少目标能被跟踪并准确预测？", fontsize=21, weight="bold")
    fig.text(.04, .86, "同帧配对    /    每个环境 12 场、2,160 次目标机会       ·       零回波计入漏检       ·       外推不计为检出", color=MUTED)
    times = np.arange(1, HORIZON + 1) * SENSOR_STEP_S
    for env, (coverage, errors, curve) in zip(ENVIRONMENTS, panels):
        group = data[env]
        bars(coverage, group)
        coverage.set_title(ENV[env] + "    /    全部目标构成  (%)", loc="left", weight="bold", color=INK)
        errors.set_title("误报数   /   ID 切换数", loc="left", weight="bold", color=INK)
        curve.set_title("全目标预测误差 ≤ 0.5 m  (%)", loc="left", weight="bold", color=INK)
        errors.axis("off")
        for index, tag in enumerate(NAMES):
            values = group[tag]
            height = 1 - (index + .5) / len(NAMES)
            errors.text(.08, height, str(values["extra"]), color=RED, fontsize=16, weight="bold", va="center")
            errors.text(.54, height, str(values["switches"]), color=INK, fontsize=16, weight="bold", va="center")
            curve.plot(times, np.array(values["within_rate"]) * 100, lw=2.5, marker=".",
                       color=COLORS[tag], label=NAMES[tag])
        curve.set(xlim=(SENSOR_STEP_S, times[-1]), ylim=(0, 100 if env == "arena" else 35))
        curve.legend(fontsize=9, loc="upper right")

    for index, (label, color) in enumerate(zip(("检出", "有回波但漏检", "零回波"), (GREEN, GAP, OCCLUDED))):
        fig.text(.11 + .126 * index, .045, "■", color=color, fontsize=15)
        fig.text(.128 + .126 * index, .045, label, color=MUTED)
    fig.text(.79, .045, "预测时域  (s)", color=MUTED)
    fig.savefig(OUTPUT / "benchmark.png", dpi=135)
    plt.close(fig)


def node(axis, left: float, top: float, title: str, detail: str, color: str):
    """@brief 在标准化坐标绘制双行模块框。
    @param[in,out] axis 架构图所在画布。
    @param left 中心横坐标。
    @param top 中心纵坐标。
    @param title 模块名。
    @param detail 输入输出与计算内容。
    @param color 模块主题色。
    """
    patch = FancyBboxPatch((left - .14, top - .064), .28, .128, boxstyle="round,pad=.005,rounding_size=.014",
                           facecolor=color, alpha=.085, edgecolor="none")
    axis.add_patch(patch)
    axis.text(left, top + .024, title, ha="center", va="center", color=color, fontsize=14, weight="bold")
    axis.text(left, top - .025, detail, ha="center", va="center", color=INK, fontsize=10)


def architecture():
    """@brief 绘制移动点云、轨迹状态和神经预测模块的实际依赖关系。"""
    fig, axis = plt.subplots(figsize=(14, 8))
    fig.subplots_adjust(0, 0, 1, 1)
    axis.axis("off")
    axis.text(.04, .917, "从移动雷达到未来 1.2 秒的三维轨迹", fontsize=22, weight="bold")
    axis.text(.04, .856, "ROS 1 Noetic     /     10 Hz     /     观测与缺测估计分开发送     /     无需建图节点", color=MUTED)
    node(axis, .18, .726, "01    同戳点云与位姿", "雷达系刚体变换  /  已配准点直接使用", BLUE)
    node(axis, .5, .726, "02    移动视点可见性", "滚动端点记忆  +  30 帧球面深度图", BLUE)
    node(axis, .82, .726, "03    检测与几何中心", "真实点簇  /  球面、柱面、包围盒", BLUE)
    node(axis, .82, .513, "04    多帧跟踪", "两轮关联  +  6 维卡尔曼滤波", GREEN)
    node(axis, .50, .513, "05    按 ID 对齐历史", "8 个时间槽  /  实测中心、时差、掩码", GREEN)
    node(axis, .18, .513, "06    物理模型与编码", "带截距的匀速拟合  /  每槽 11 维", GREEN)
    node(axis, .18, .30, "07    GRU 残差分支", "11 → 48 → 36  /  12 个三维修正量", AMBER)
    node(axis, .50, .30, "08    自适应门控", "31 → 24 → 12  /  每步一个权重", AMBER)
    node(axis, .82, .30, "09    逐步融合输出", "CV 基线 + 权重 × 残差  /  12 × 3", AMBER)

    # 主数据通路蛇形排列，基线和历史特征另走旁路。
    for start, end in [((.327, .726), (.352, .726)), ((.647, .726), (.672, .726)),
                       ((.82, .652), (.82, .586)), ((.673, .513), (.648, .513)),
                       ((.353, .513), (.328, .513)), ((.18, .44), (.18, .373)),
                       ((.327, .30), (.352, .30)), ((.647, .30), (.672, .30))]:
        axis.annotate("", xy=end, xytext=start, arrowprops=dict(arrowstyle="->", color=MUTED, lw=1.8))
    axis.text(.37, .406, "历史特征也进入门控，匀速基线直接参与最终融合", fontsize=10, color=MUTED)
    axis.text(.04, .136, "历史不足时    1 次实测保持位置    /    2–3 次实测使用 CV    /    4 次及以上启用融合", color=INK, fontsize=12)
    axis.text(.04, .074, "失联时    最多外推 0.5 s，不回填观测    /    轨迹 ID 最多保留 0.8 s    /    无新扫描不更新", color=MUTED, fontsize=12)
    fig.savefig(OUTPUT / "architecture.png", dpi=135)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    configure(parser.parse_args().font)
    benchmark()
    architecture()
