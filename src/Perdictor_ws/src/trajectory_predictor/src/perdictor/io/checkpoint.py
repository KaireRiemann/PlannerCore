from pathlib import Path

import torch

from perdictor.core.model import Forecast, HISTORY, HORIZON

VERSION = 1


def save_model(model: Forecast, path: Path, step_s: float):
    """@brief 导出仅含参数和时序契约的单模型文件，调用者独占输出路径。
    @param model 已按验证集选择的模型。
    @param path 目标文件路径。
    @param step_s 对应未来步长（秒）。
    """
    torch.save(dict(version=VERSION, mode=model.mode, history=HISTORY, horizon=HORIZON,
                    step_s=step_s, weights=model.state_dict()), path)


def load_model(path: Path, mode: str, step_s: float) -> Forecast:
    """@brief 在 CPU 加载匹配的权重，避免误用行人模型的时间尺度。
    @param path 本地可信来源权重路径。
    @param mode 期望预测模式。cv 不读取文件。
    @param step_s 未来步长（秒）。
    @return 独立推理模型，缺失、权重不匹配或非法时抛出异常。
    """
    model = Forecast(mode)
    if mode == "cv":
        return model.eval()
    state = torch.load(path, map_location="cpu", weights_only=True)
    expected = dict(version=VERSION, mode=mode, history=HISTORY, horizon=HORIZON, step_s=step_s)
    if any(state.get(key) != value for key, value in expected.items()):
        raise ValueError("Checkpoint contract mismatch")
    model.load_state_dict(state["weights"])
    if not all(torch.isfinite(value).all() for value in model.parameters()):
        raise ValueError("Invalid network parameters")
    return model.eval()


def load_patch(path: Path):
    """@brief 从本地读取匹配格式的逐点分类器，供独立设备部署。
    @param path 可信的 PyTorch 参数文件。
    @return CPU 上的推理模块，版本、权重布局或数值异常时拒绝启动。
    """
    from perdictor.frontend.temporal import PatchNet, VERSION as PATCH_VERSION

    state = torch.load(path, map_location="cpu", weights_only=True)
    if state.get("version") != PATCH_VERSION:
        raise ValueError("Patch classifier version mismatch")
    model = PatchNet()
    model.load_state_dict(state["model"])
    if not all(torch.isfinite(value).all() for value in model.parameters()):
        raise ValueError("Invalid patch classifier weights")
    return model.eval()


def load_sparse(path: Path):
    """@brief 加载冻结的跨帧运动补偿判别器，仅接收本地可信权重。
    @param path PyTorch 权重文件路径。
    @return CPU 上独立模型，版本错误、布局不符或含非有限参数时拒绝启动。
    """
    from perdictor.frontend.accumulation import SparseNet, VERSION as SPARSE_VERSION

    state = torch.load(path, map_location="cpu", weights_only=True)
    if state.get("version") != SPARSE_VERSION:
        raise ValueError("Sparse classifier version mismatch")
    model = SparseNet()
    model.load_state_dict(state["model"])
    if not all(torch.isfinite(value).all() for value in model.parameters()):
        raise ValueError("Invalid sparse classifier weights")
    return model.eval()
