"""离线生成 V2-M 字节模式的基准码及各位异或差分。运行时无需 qrcode。"""
from pathlib import Path
import numpy as np
import qrcode


def encode(text, mask):
    qr = qrcode.QRCode(version=2, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       border=0, mask_pattern=mask)
    qr.add_data(qrcode.util.QRData(text, mode=qrcode.util.MODE_8BIT_BYTE))
    qr.make(fit=False)
    return np.array(qr.modules)


if __name__ == '__main__':
    base = '000+000+000+000'
    masks = [encode(base, m) for m in range(8)]
    # 长度和模式固定时，数据与纠错码的变化对 XOR 是线性的。
    delta = [encode(base[:i] + digit + base[i+1:], 0) ^ masks[0]
             for i, ch in enumerate(base) if ch != '+' for digit in '124']
    path = Path(__file__).resolve().parents[1] / 'agv_vision/task_qr_basis.npz'
    np.savez_compressed(path, masks=masks, delta=delta)
