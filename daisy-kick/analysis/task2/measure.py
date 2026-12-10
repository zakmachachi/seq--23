#!/usr/bin/env python3
"""Create time-domain and spectrum captures for the Task 2 kick changes."""
import cmath
import csv
import math
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RATE = 48000
PRE = ROOT / "before"
POST = ROOT / "after"
MODELS = ("clean", "mackie", "tube")


def read(path):
    raw = path.read_bytes()
    return list(struct.unpack("<%df" % (len(raw) // 4), raw))


def onset(x):
    for i in range(RATE // 5, len(x)):
        if abs(x[i]) > 1e-4:
            return i
    raise RuntimeError("no kick onset found")


def rms(values):
    return math.sqrt(sum(v * v for v in values) / max(1, len(values)))


def fft(values):
    n = len(values)
    a = [complex(v, 0.0) for v in values]
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        root = cmath.exp(-2j * math.pi / length)
        half = length >> 1
        for base in range(0, n, length):
            w = 1 + 0j
            for k in range(half):
                u, v = a[base + k], a[base + k + half] * w
                a[base + k], a[base + k + half] = u + v, u - v
                w *= root
        length <<= 1
    return a


def logdb(x):
    return 20 * math.log10(max(x, 1e-12))


def svg(path, width, height, body):
    path.write_text(
        "<svg xmlns='http://www.w3.org/2000/svg' width='%d' height='%d' viewBox='0 0 %d %d'>"
        "<rect width='100%%' height='100%%' fill='#10151d'/>%s</svg>"
        % (width, height, width, height, body)
    )


def line(points, color, width=1.4):
    return "<polyline fill='none' stroke='%s' stroke-width='%s' points='%s'/>" % (
        color, width, " ".join("%.2f,%.2f" % p for p in points)
    )


def text(x, y, value, color="#d7e0ea", size=13):
    return "<text x='%s' y='%s' fill='%s' font-family='monospace' font-size='%s'>%s</text>" % (
        x, y, color, size, value
    )


data = {}
metrics = []
spectra = {}
for model in MODELS:
    for label, folder in (("before", PRE), ("after", POST)):
        x = read(folder / (model + ".f32"))
        start = onset(x)
        data[label, model] = (x, start)
        peak = max(abs(v) for v in x)
        metrics.append({
            "stage": label,
            "model": model,
            "peak": peak,
            "rms_whole_render": rms(x),
            "peak_0_20ms": max(abs(v) for v in x[start:start + RATE // 50]),
            "peak_20_100ms": max(abs(v) for v in x[start + RATE // 50:start + RATE // 10]),
            "peak_100_500ms": max(abs(v) for v in x[start + RATE // 10:start + RATE // 2]),
            "rms_0_20ms": rms(x[start:start + RATE // 50]),
            "rms_20_100ms": rms(x[start + RATE // 50:start + RATE // 10]),
            "rms_100_500ms": rms(x[start + RATE // 10:start + RATE // 2]),
            "samples_above_0.93": sum(abs(v) > .93 for v in x),
            "external_gain_plus_12dB_peak": peak * 3.9810717,
            "external_gain_plus_12dB_over_1": sum(abs(v) * 3.9810717 > 1 for v in x),
            "finite": all(math.isfinite(v) for v in x),
        })
        # 4096-point Hann-windowed punch-region spectrum, 20..105.3 ms.
        first = start + RATE // 50
        n = 4096
        samples = x[first:first + n]
        window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
        spectrum = fft([v * w for v, w in zip(samples, window)])
        scale = 2.0 / sum(window)
        spectra[label, model] = [logdb(abs(v) * scale) for v in spectrum[:n // 2 + 1]]

with (ROOT / "metrics.csv").open("w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=list(metrics[0]))
    writer.writeheader()
    writer.writerows(metrics)

with (ROOT / "punch_spectrum.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["hz"] + [stage + "_" + model for stage in ("before", "after") for model in MODELS])
    for i in range(2049):
        writer.writerow([i * RATE / 4096] + [spectra[stage, model][i] for stage in ("before", "after") for model in MODELS])

with (ROOT / "waveform_0_200ms.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["ms", "before", "after"])
    xb, sb = data["before", "clean"]
    xa, sa = data["after", "clean"]
    for i in range(0, RATE // 5, 8):
        writer.writerow([i * 1000 / RATE, xb[sb + i], xa[sa + i]])

with (ROOT / "envelope_1ms.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["ms", "before_rms", "after_rms"])
    xb, sb = data["before", "clean"]
    xa, sa = data["after", "clean"]
    for ms in range(1000):
        a, b = ms * 48, (ms + 1) * 48
        writer.writerow([ms, rms(xb[sb + a:sb + b]), rms(xa[sa + a:sa + b])])

colors = {"before": "#9aa6b2", "after": "#34d399"}
parts = [text(18, 22, "Kick waveform, clean path (first 200 ms)"),
         text(820, 22, "grey before / green after")]
for stage in ("before", "after"):
    x, start = data[stage, "clean"]
    points = []
    for i in range(0, RATE // 5, 8):
        points.append((35 + 850 * i / (RATE // 5), 140 - 100 * x[start + i]))
    parts.append(line(points, colors[stage], 1.0))
for ms in (0, 20, 40, 60, 80, 100, 150, 200):
    px = 35 + 850 * ms / 200
    parts.append("<path d='M%.1f 40V240' stroke='#334155'/>" % px)
    parts.append(text(px - 8, 258, str(ms), size=10))
parts.extend([text(18, 285, "The body-level increase is confined to the 20-100 ms SHAPE impact contour."),
              "<path d='M35 240H885' stroke='#64748b'/>", "<path d='M35 40V240' stroke='#64748b'/>"])
svg(ROOT / "waveform.svg", 910, 300, "".join(parts))

parts = [text(18, 22, "1 ms RMS envelope (clean path)"), text(820, 22, "grey before / green after")]
for stage in ("before", "after"):
    x, start = data[stage, "clean"]
    points = []
    for ms in range(0, 1000, 2):
        v = rms(x[start + ms * 48:start + (ms + 1) * 48])
        points.append((35 + 850 * ms / 1000, 235 - 190 * min(1, v / .55)))
    parts.append(line(points, colors[stage], 1.7))
for ms in (0, 20, 100, 200, 400, 600, 800, 1000):
    px = 35 + 850 * ms / 1000
    parts.append("<path d='M%.1f 40V240' stroke='#334155'/>" % px)
    parts.append(text(px - 10, 258, str(ms), size=10))
parts.extend([text(18, 285, "Maximum DECAY is measured separately; this matched patch uses 0.72."),
              "<path d='M35 240H885' stroke='#64748b'/>", "<path d='M35 40V240' stroke='#64748b'/>"])
svg(ROOT / "envelope.svg", 910, 300, "".join(parts))

parts = [text(18, 22, "Punch-region spectrum, Hann FFT, 20-105 ms, dBFS")]
for stage, color in (("before", "#9aa6b2"), ("after", "#34d399")):
    for model, dash in (("clean", ""), ("mackie", "4 2"), ("tube", "1 2")):
        vals = spectra[stage, model]
        pts = []
        for i in range(0, 2049, 4):
            hz = i * RATE / 4096
            if hz < 20 or hz > 12000:
                continue
            px = 40 + 840 * math.log(hz / 20) / math.log(12000 / 20)
            py = 240 - 190 * max(0, min(1, (vals[i] + 90) / 90))
            pts.append((px, py))
        path = line(pts, color, 1.3)
        if dash:
            path = path.replace("stroke-width='1.3'", "stroke-width='1.3' stroke-dasharray='%s'" % dash)
        parts.append(path)
for hz in (30, 60, 120, 250, 500, 1000, 3000, 6000, 12000):
    px = 40 + 840 * math.log(hz / 20) / math.log(12000 / 20)
    parts.append("<path d='M%.1f 40V240' stroke='#334155'/>" % px)
    parts.append(text(px - 12, 258, str(hz), size=9))
parts.extend([text(40, 282, "solid clean | dashed Mackie | dotted Tube; grey before, green after"),
              "<path d='M40 240H880' stroke='#64748b'/>", "<path d='M40 40V240' stroke='#64748b'/>"])
svg(ROOT / "spectrum.svg", 910, 300, "".join(parts))

print("Wrote metrics.csv, waveform/envelope captures, and punch_spectrum.csv")
