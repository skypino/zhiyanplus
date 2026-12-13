"""模拟 接收端 send_block -> 手持端 ota_data 的重组逻辑，验证丢包重传能否恢复。"""
import struct

DATA_MAX = 234
BLOCK = 4096

def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def send_block(seq, data):
    """接收端: 拆包, last 包带整块 CRC16 (与 C 实现一致)"""
    block_crc = crc16(data)
    pkts, off, idx = [], 0, 0
    while off < len(data):
        n = min(DATA_MAX, len(data) - off)
        last = (off + n) >= len(data)
        pkts.append({"block": seq, "index": idx, "len": n, "last": int(last),
                     "block_crc": block_crc if last else 0,
                     "data": data[off:off+n]})
        off += n; idx += 1
    return pkts

class Handheld:
    """手持端 ota_data() 逻辑 (含 B1 修复: index==0 重开块)"""
    def __init__(self):
        self.cur_block = 0
        self.cur_index = 0
        self.buf = bytearray()
        self.written = bytearray()
        self.acks = []

    def feed(self, p):
        b, i = p["block"], p["index"]
        if b < self.cur_block:
            if p["last"]: self.acks.append((b, 0))   # 已确认块补 ACK
            return
        if b > self.cur_block:
            return
        if i == 0:                 # ← B1 修复点
            self.buf = bytearray()
            self.cur_index = 0
        if i != self.cur_index:
            return                  # 乱序丢弃
        self.buf += p["data"]; self.cur_index += 1
        if p["last"]:
            if crc16(bytes(self.buf)) != p["block_crc"]:
                self.acks.append((b, 1))      # RETRY
                self.buf = bytearray(); self.cur_index = 0
                return
            self.written += self.buf
            self.acks.append((b, 0))          # OK
            self.cur_block += 1
            self.cur_index = 0; self.buf = bytearray()

def run(drop_index=None, label=""):
    data = bytes((i * 7 + 3) & 0xFF for i in range(BLOCK))
    hh = Handheld()
    pkts = send_block(0, data)
    print(f"{label}: 块 0 共 {len(pkts)} 包, 整块 CRC16=0x{crc16(data):04X}")
    # 第一轮: 故意丢掉 drop_index 这一包
    for p in pkts:
        if drop_index is not None and p["index"] == drop_index:
            continue
        hh.feed(dict(p))
    ok = len(hh.written) == BLOCK
    print(f"  首轮弃包 index={drop_index}: 写入 {len(hh.written)}/{BLOCK} B, "
          f"ACK={hh.acks[-1] if hh.acks else None}, 成功={ok}")
    # 第二轮: 接收端重传整块 (从 index=0 开始)
    for p in pkts:
        hh.feed(dict(p))
    ok2 = len(hh.written) == BLOCK and hh.written == data
    print(f"  重传后: 写入 {len(hh.written)} B, ACK={hh.acks[-1] if hh.acks else None}, "
          f"数据一致={hh.written == data}")
    return ok2

print("=== 验证 B1: 块内丢包后整块重传能否恢复 ===")
allok = True
for d in (None, 0, 5, 12, 17):
    allok &= run(d, f"丢包 {d}")
print()
print("结论:", "全部恢复 ✓" if allok else "存在无法恢复的路径 ✗")

# ---------------------------------------------------------------------------
# 损坏注入用例（块级 CRC16 必须拦住单比特翻转）
# ---------------------------------------------------------------------------
def run_corrupt(byte_pos):
    data = bytes((i * 7 + 3) & 0xFF for i in range(BLOCK))
    hh = Handheld()
    pkts = send_block(0, data)
    for p in pkts:
        q = dict(p)
        q["data"] = bytearray(q["data"])
        start = sum(len(x["data"]) for x in pkts[: p["index"]])
        if start <= byte_pos < start + p["len"]:
            q["data"][byte_pos - start] ^= 0x01  # 单比特翻转
        q["data"] = bytes(q["data"])
        hh.feed(q)
    detected = any(a[1] == 1 for a in hh.acks)
    print(f"  翻转 byte {byte_pos:4d}: 写入 {len(hh.written)} B, "
          f"ACK={hh.acks[-1] if hh.acks else None}, 检出={detected}")
    return detected and len(hh.written) == 0

print()
print("=== 单比特翻转必须被块 CRC 检出且不写入 ===")
ok2 = all(run_corrupt(pos) for pos in (0, 1000, 2048, 4095))
print("结论:", "全部检出 ✓" if ok2 else "存在漏检 ✗")
