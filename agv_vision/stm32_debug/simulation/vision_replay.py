"""按记录时间回放视觉原始帧，仅用于复现协议与等待，不替代闭环相机模型。"""
import csv


class VisionReplay:
    def __init__(self, filename):
        self.rows = []
        last = None
        elapsed = 0.
        with open(filename, encoding='utf-8-sig', newline='') as f:
            for row in csv.DictReader(f):
                data = bytes.fromhex(row.get('frame_hex', ''))
                stamp = int(row['rx_us'])
                if not data:
                    continue
                if len(data) > 100:
                    raise ValueError('视觉帧超过100字节')
                if last is not None:
                    elapsed += ((stamp-last) & 0xffffffff) / 1000000.
                self.rows.append((elapsed, data))
                last = stamp
                if len(self.rows) > 100000:
                    raise ValueError('回放文件过大，请截取一次调试记录')
        if not self.rows:
            raise ValueError('没有frame_hex/rx_us视觉数据，请选择视觉记录目录中的vision.csv')
        self.index = 0
        self.elapsed = 0.
        self.step_remainder = 0.

    def advance(self, engine, seconds):
        # 实际C仿真为5ms周期，保留余数避免每帧取整造成累计时间漂移。
        self.step_remainder += seconds
        steps = int((self.step_remainder + 1e-10)/.005)
        if steps:
            engine.tick(steps*.005)
            self.step_remainder -= steps*.005

    def tick(self, engine, seconds):
        end = self.elapsed + seconds
        while self.index < len(self.rows) and self.rows[self.index][0] <= end:
            stamp = self.rows[self.index][0]
            if stamp > self.elapsed:
                self.advance(engine, stamp-self.elapsed)
                self.elapsed = stamp
            engine.wire(self.rows[self.index][1])
            self.index += 1
        if end > self.elapsed:
            self.advance(engine, end-self.elapsed)
        self.elapsed = end

    @property
    def finished(self):
        return self.index == len(self.rows)
