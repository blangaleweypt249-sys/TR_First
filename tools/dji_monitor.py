"""DAP 上位机：电机实时曲线 + 在线改舵向双环 PID

用法（在任意目录执行）：
  py dji_monitor.py --elf <axf> --mode master --gui
  py dji_monitor.py --elf <axf> --mode slave  --gui
  py dji_monitor.py --elf <axf> --mode slave  --csv log.csv --seconds 30
  py dji_monitor.py --elf <axf> --mode slave  --read
  py dji_monitor.py --elf <axf> --mode slave  --set speed kp 12
  py dji_monitor.py --elf <axf> --mode slave  --set pos kd 200
  py dji_monitor.py --elf <axf> --dump

主控模式：读 helm_motor[0..3] 的角度/目标/转速/电流/温度
舵板模式：读 dji_motor[0] 的同一组值，并可改 position_pid / speed_pid
"""
import argparse
import csv
import math
import struct
import sys
import time
import tkinter as tk
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

REPO = Path(__file__).resolve().parent.parent
DEFAULT_ELF = {
    'master': REPO / 'TR_First' / 'MDK-ARM' / 'TR_First' / 'TR_First.axf',
    'slave': REPO / 'DJI_Steer' / 'MDK-ARM' / 'DJI2006_Slave' / 'DJI2006_Slave.axf',
}


# ---------------- DWARF 解析 ----------------

def die_name(die):
    a = die.attributes.get('DW_AT_name')
    if a is None:
        return None
    v = a.value
    if isinstance(v, bytes):
        v = v.decode('utf-8', 'ignore')
    return v


def die_type(die, by_off):
    a = die.attributes.get('DW_AT_type')
    if a is None:
        return None
    val = a.value
    if a.form in ('DW_FORM_ref1', 'DW_FORM_ref2', 'DW_FORM_ref4', 'DW_FORM_ref8', 'DW_FORM_ref_udata'):
        return by_off.get(die.cu.cu_offset + val)
    return by_off.get(val)


def var_address(die):
    a = die.attributes.get('DW_AT_location')
    if a is None:
        return None
    v = a.value
    if isinstance(v, bytes):
        v = list(v)
    if isinstance(v, (list, tuple)) and len(v) >= 5 and v[0] == 0x03:
        return int.from_bytes(bytes(v[1:5]), 'little')
    return None


def struct_members(die, by_off):
    out = {}
    t = die_type(die, by_off)
    while t is not None and t.tag in ('DW_TAG_typedef', 'DW_TAG_const_type'):
        t = die_type(t, by_off)
    if t is None:
        return out
    for c in t.iter_children():
        if c.tag != 'DW_TAG_member':
            continue
        name = die_name(c)
        off = c.attributes.get('DW_AT_data_member_location')
        if name is None or off is None:
            continue
        out[name] = (int(off.value), die_type(c, by_off))
    return out


def type_size(die, by_off):
    t = die
    while t is not None and t.tag in ('DW_TAG_typedef', 'DW_TAG_const_type'):
        t = die_type(t, by_off)
    if t is None:
        return None
    a = t.attributes.get('DW_AT_byte_size')
    return int(a.value) if a is not None else None


class Layout:
    def __init__(self, elf_path, mode):
        self.elf_path = elf_path
        self.mode = mode
        f = ELFFile(open(elf_path, 'rb'))
        dw = f.get_dwarf_info()
        dies = []
        for cu in dw.iter_CUs():
            for die in cu.iter_DIEs():
                dies.append(die)
        by_off = {d.offset: d for d in dies}
        self.var_name = 'helm_motor' if mode == 'master' else 'dji_motor'
        var = None
        for d in dies:
            if d.tag == 'DW_TAG_variable' and die_name(d) == self.var_name:
                var = d
                break
        if var is None:
            raise RuntimeError('ELF 里找不到变量 ' + self.var_name)
        self.base = var_address(var)
        if self.base is None:
            raise RuntimeError('变量没有地址 ' + self.var_name)
        t = die_type(var, by_off)
        while t is not None and t.tag == 'DW_TAG_typedef':
            t = die_type(t, by_off)
        if t is None or t.tag != 'DW_TAG_array_type':
            raise RuntimeError(self.var_name + ' 不是数组')
        self.count = 1
        for c in t.iter_children():
            if c.tag == 'DW_TAG_subrange_type':
                a = c.attributes.get('DW_AT_count')
                if a is not None:
                    self.count = int(a.value)
        elem = die_type(t, by_off)
        self.elem_size = type_size(elem, by_off)
        self.members = struct_members(elem, by_off)
        self.pid = {}
        for pname in ('speed_pid', 'position_pid'):
            if pname in self.members:
                self.pid[pname] = struct_members(self.members[pname][1], by_off)

    def addr(self, i, member, sub=None):
        a = self.base + i * self.elem_size + self.members[member][0]
        if sub is not None:
            a += self.pid[member][sub][0]
        return a

    def field(self, i, member):
        return self.members[member][0] + self.base + i * self.elem_size

    def dump(self):
        print('变量 %s @0x%08X 数量 %d 元素大小 %d' % (self.var_name, self.base, self.count, self.elem_size))
        for n, (o, _t) in self.members.items():
            print('  +%3d %s' % (o, n))
        for pn, mem in self.pid.items():
            print('  %s:' % pn)
            for n, (o, _t) in mem.items():
                print('    +%3d %s' % (o, n))


# ---------------- DAP 读写 ----------------

class Target:
    def __init__(self, probe=None, freq=500000):
        last = None
        for _ in range(3):
            try:
                self.session = ConnectHelper.session_with_chosen_probe(
                    unique_id=probe, blocking=False, target_override='cortex_m',
                    connect_mode='attach', options={'frequency': freq, 'auto_unlock': False})
                if self.session is None:
                    raise RuntimeError('没有检测到 DAP 探针，检查 USB 和 SWD 连线')
                self.session.open()
                self.t = self.session.target
                self._prev = {}
                return
            except Exception as e:
                last = e
                time.sleep(1.0)
        raise RuntimeError('连接目标失败: %s' % last)

    def close(self):
        try:
            self.session.close()
        except Exception:
            pass

    def f32(self, addr):
        return struct.unpack('<f', struct.pack('<I', self.t.read32(addr)))[0]

    def i16(self, addr):
        w = self.t.read32(addr & ~3)
        v = (w >> 16) & 0xFFFF if (addr & 2) else w & 0xFFFF
        return struct.unpack('<h', struct.pack('<H', v))[0]

    def u8(self, addr):
        w = self.t.read32(addr & ~3)
        return (w >> (8 * (addr & 3))) & 0xFF

    def write_f32(self, addr, value):
        self.t.write32(addr, struct.unpack('<I', struct.pack('<f', float(value)))[0])

    def read_snapshot(self, layout):
        if layout.mode == 'slave':
            cmax = self.f32(layout.field(0, 'current_max'))
            scale = ((10.0 if cmax < 12000.0 else 20.0) / cmax) if cmax > 1.0 else 0.001
        else:
            scale = 0.001  # 2006: 10000 = 10A
        now = time.time()
        out = []
        for i in range(layout.count):
            angle = self.f32(layout.field(i, 'Feedback_angle' if layout.mode == 'master' else 'angle'))
            target = self.f32(layout.field(i, 'target_position'))
            if layout.mode == 'master':
                prev = self._prev.get(i)
                self._prev[i] = (angle, now)
                speed = (angle - prev[0]) / (now - prev[1]) if prev and now - prev[1] > 1e-4 else 0.0
                current = float(self.i16(layout.field(i, 'Feedback_current'))) * scale
                temp = float(self.u8(layout.field(i, 'Feedback_temp'))) if 'Feedback_temp' in layout.members else 0.0
            else:
                speed = float(self.i16(layout.field(i, 'speed_rpm')))
                current = float(self.i16(layout.field(i, 'torque'))) * scale
                temp = float(self.u8(layout.field(i, 'temperature')))
            out.append((angle, target, speed, current, temp))
        return out


# ---------------- 界面 ----------------

class Scope:
    """滚动曲线：左边带刻度、底部带秒数、每格下面标当前值"""
    MARGIN_L = 62
    MARGIN_R = 12
    MARGIN_T = 20
    MARGIN_B = 22
    KEEP = 600

    def __init__(self, root, layout, target, hz=30, seconds=0, csv_path=None):
        self.root = root
        self.layout = layout
        self.target = target
        self.hz = max(1, hz)
        self.period = max(5, int(1000 / self.hz))
        self.seconds = seconds
        self.t0 = time.time()
        self.n = layout.count
        self.csv_path_name = csv_path or ''
        self.names = ['角度 / 目标 (deg)', '转速 (deg/s)' if layout.mode == 'master' else '转速 (rpm)', '电流 (A)', '温度 (℃)']
        self.colors = ['#e6194b', '#3cb44b', '#4363d8', '#f58231', '#911eb4']
        self.data = []
        self.csv_file = None
        self.csv_writer = None
        if csv_path:
            self.csv_file = open(csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            head = ['t']
            for nm in ['angle', 'target', 'speed', 'current', 'temp']:
                for i in range(self.n):
                    head.append('%s_%d' % (nm, i))
            self.csv_writer.writerow(head)
            self.csv_file.flush()

        w, h = 980, 150
        self.canvas = []
        self.value_labels = []
        for k in range(4):
            cv = tk.Canvas(root, width=w, height=h, bg='white', highlightthickness=1,
                           highlightbackground='#c8c8c8')
            cv.grid(row=k * 2, column=0, padx=6, pady=(5, 0))
            self.canvas.append(cv)
            lb = tk.Label(root, text='', anchor='w', font=('Consolas', 9))
            lb.grid(row=k * 2 + 1, column=0, sticky='w', padx=10)
            self.value_labels.append(lb)
        self.info = tk.Label(root, text='', anchor='w', font=('Consolas', 8), fg='#666')
        self.info.grid(row=8, column=0, sticky='w', padx=10, pady=(2, 4))
        self.root.after(self.period, self.tick)

    @staticmethod
    def nice(lo, hi, n=5):
        span = hi - lo
        if span <= 1e-9:
            span = 1.0
        step = span / n
        mag = 10.0 ** math.floor(math.log10(step))
        for m in (1.0, 2.0, 5.0, 10.0):
            if step <= m * mag:
                step = m * mag
                break
        lo = math.floor(lo / step) * step
        hi = math.ceil(hi / step) * step
        ticks = []
        v = lo
        while v <= hi + step * 0.5:
            ticks.append(v)
            v += step
        return lo, hi, ticks

    @staticmethod
    def fmt(v):
        if abs(v) >= 100.0:
            return '%.0f' % v
        if abs(v) >= 10.0:
            return '%.1f' % v
        return '%.2f' % v

    def draw(self, k, series, dashed=None, note=''):
        cv = self.canvas[k]
        cv.delete('all')
        w = int(cv['width'])
        h = int(cv['height'])
        ml, mr, mt, mb = self.MARGIN_L, self.MARGIN_R, self.MARGIN_T, self.MARGIN_B
        pw = w - ml - mr
        ph = h - mt - mb
        dashed = dashed or set()
        vals = [v for s in series for v in s]
        if not vals:
            vals = [0.0, 1.0]
        lo, hi = min(vals), max(vals)
        if hi - lo < 1e-6:
            hi = lo + 1.0
        pad = (hi - lo) * 0.08
        lo, hi, ticks = self.nice(lo - pad, hi + pad)

        cv.create_text(ml, 8, anchor='w', text=self.names[k] + '   ' + note,
                       fill='#222', font=('Microsoft YaHei', 9, 'bold'))

        for v in ticks:
            y = mt + ph * (hi - v) / (hi - lo)
            cv.create_line(ml, y, ml + pw, y, fill='#ececec')
            cv.create_text(ml - 5, y, anchor='e', text=self.fmt(v), fill='#666',
                           font=('Consolas', 8))
        if lo < 0.0 < hi:
            y = mt + ph * (hi - 0.0) / (hi - lo)
            cv.create_line(ml, y, ml + pw, y, fill='#b0b0b0')

        secs = self.KEEP / self.hz
        t_step = 5 if secs > 12 else 2
        s = 0
        while s <= secs + 0.01:
            x = ml + pw * s / secs
            cv.create_line(x, mt, x, mt + ph, fill='#f5f5f5')
            cv.create_text(x, mt + ph + 6, anchor='n', text='-%ds' % int(secs - s),
                           fill='#999', font=('Consolas', 8))
            s += t_step

        for idx, s in enumerate(series):
            pts = []
            m = len(s)
            for j, v in enumerate(s):
                x = ml + pw * (self.KEEP - m + j) / (self.KEEP - 1)
                y = mt + ph * (hi - v) / (hi - lo)
                pts.extend([x, y])
            if len(pts) >= 4:
                color = self.colors[idx % len(self.colors)]
                if idx in dashed:
                    cv.create_line(*pts, fill=color, width=1, dash=(4, 3))
                else:
                    cv.create_line(*pts, fill=color, width=2)

    def tick(self):
        try:
            snap = self.target.read_snapshot(self.layout)
        except Exception as e:
            self.info.config(text='读取失败: %s' % e)
            self.root.after(self.period, self.tick)
            return
        t = time.time() - self.t0
        self.data.append(snap)
        if len(self.data) > self.KEEP:
            self.data.pop(0)

        if self.csv_writer:
            row = ['%.3f' % t]
            for k in range(5):
                for i in range(self.n):
                    row.append('%.3f' % snap[i][k])
            self.csv_writer.writerow(row)
            self.csv_file.flush()

        n = self.n
        self.draw(0, [tuple(d[i][0] for d in self.data) for i in range(n)] +
                     [tuple(d[i][1] for d in self.data) for i in range(n)],
                  dashed=set(range(n, 2 * n)), note='实线=实际  虚线=目标')
        self.draw(1, [tuple(d[i][2] for d in self.data) for i in range(n)], note='')
        self.draw(2, [tuple(d[i][3] for d in self.data) for i in range(n)], note='')
        self.draw(3, [tuple(d[i][4] for d in self.data) for i in range(n)], note='')

        self.value_labels[0].config(text='实际/目标  ' + '   '.join(
            '%d: %s / %s' % (i + 1, self.fmt(snap[i][0]), self.fmt(snap[i][1])) for i in range(n)))
        self.value_labels[1].config(text='转速  ' + '   '.join(
            '%d: %.0f rpm' % (i + 1, snap[i][2]) for i in range(n)))
        self.value_labels[2].config(text='电流  ' + '   '.join(
            '%d: %.2f A' % (i + 1, snap[i][3]) for i in range(n)))
        self.value_labels[3].config(text='温度  ' + '   '.join(
            '%d: %.0f ℃' % (i + 1, snap[i][4]) for i in range(n)))
        self.info.config(text='t=%.1fs   保存: %s' % (t, self.csv_path_name))

        if self.seconds and t >= self.seconds:
            self.close()
            self.root.quit()
            return
        self.root.after(self.period, self.tick)

    def close(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None

def detect(target):
    """探针接的是主控还是舵板：按两边 RAM 里的电机数据特征判断"""
    for mode in ('master', 'slave'):
        elf = DEFAULT_ELF[mode]
        if not elf.exists():
            continue
        lay = Layout(str(elf), mode)
        try:
            if mode == 'master':
                ok = (0 <= target.u8(lay.field(0, 'type')) <= 1
                      and 1 <= target.u8(lay.field(0, 'board_id')) <= 6
                      and 1 <= target.u8(lay.field(0, 'motor_id')) <= 3
                      and 10.0 <= target.f32(lay.field(0, 'ratio')) <= 100.0)
            else:
                ok = (40.0 <= target.f32(lay.field(0, 'ratio')) <= 100.0
                      and 400.0 <= target.f32(lay.field(0, 'speed_max')) <= 600.0
                      and 5000.0 <= target.f32(lay.field(0, 'current_max')) <= 20000.0)
        except Exception:
            ok = False
        if ok:
            return mode, lay
    raise RuntimeError('连上了探针，但读不出主控/舵板的电机数据，确认探针接的是这两块板之一')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['auto', 'master', 'slave'], default='auto')
    ap.add_argument('--elf', default=None, help='不给就用仓库里默认的 axf')
    ap.add_argument('--probe', default=None, help='探针 UID，不填自动选')
    ap.add_argument('--freq', type=int, default=500000, help='SWD 时钟，默认 500k')
    ap.add_argument('--hz', type=int, default=30)
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--csv', default=None)
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--headless', action='store_true', help='只记数据不开界面')
    ap.add_argument('--read', action='store_true')
    ap.add_argument('--dump', action='store_true')
    ap.add_argument('--set', nargs=3, metavar=('LOOP', 'FIELD', 'VALUE'))
    args = ap.parse_args()

    if args.dump:
        for mode in ('master', 'slave'):
            print('==', mode)
            Layout(str(DEFAULT_ELF[mode]), mode).dump()
        return

    target = Target(args.probe, args.freq)
    try:
        if args.mode == 'auto':
            mode, layout = detect(target)
            print('自动识别: %s' % mode)
        else:
            mode = args.mode
            layout = Layout(args.elf or str(DEFAULT_ELF[mode]), mode)

        if args.read:
            for i, s in enumerate(target.read_snapshot(layout)):
                print('motor%d: angle=%.2f target=%.2f speed=%.1f current=%.1f temp=%.1f' % (i, *s))
            if mode == 'slave':
                for pn in ('position_pid', 'speed_pid'):
                    vals = [target.f32(layout.addr(0, pn, f)) for f in ('kp', 'ki', 'kd')]
                    print('%s: kp=%.4f ki=%.4f kd=%.4f' % (pn, vals[0], vals[1], vals[2]))
            return

        if args.set:
            loop, field, value = args.set
            pname = 'position_pid' if loop in ('pos', 'position') else 'speed_pid'
            target.write_f32(layout.addr(0, pname, field), float(value))
            print('写入 %s.%s = %s' % (pname, field, value))
            return

        if not args.csv:
            logs = Path(__file__).resolve().parent / 'logs'
            logs.mkdir(exist_ok=True)
            args.csv = str(logs / ('%s_%s.csv' % (mode, time.strftime('%Y%m%d_%H%M%S'))))
        print('保存到 %s' % args.csv)

        if not args.headless:
            root = tk.Tk()
            root.title('DAP 电机曲线 (%s)' % mode)
            Scope(root, layout, target, args.hz, args.seconds, args.csv)
            root.mainloop()
        else:
            path = args.csv
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                head = ['t']
                for nm in ['angle', 'target', 'speed', 'current', 'temp']:
                    for i in range(layout.count):
                        head.append('%s_%d' % (nm, i))
                w.writerow(head)
                t0 = time.time()
                while True:
                    t = time.time() - t0
                    if args.seconds and t >= args.seconds:
                        break
                    snap = target.read_snapshot(layout)
                    row = ['%.3f' % t]
                    for k in range(5):
                        for i in range(layout.count):
                            row.append('%.3f' % snap[i][k])
                    w.writerow(row)
                    f.flush()
                    time.sleep(1.0 / args.hz)
    finally:
        target.close()


if __name__ == '__main__':
    try:
        main()
    except RuntimeError as e:
        print(e)
        sys.exit(1)
