"""Behavioural simulations of the rev B power path (numpy only; NOT vendor models). python sim/power_stage.py
1 hot-swap start-up  2 start into a short  3 bus-capacitor ripple  4 input surge clamp  5 regeneration."""
import numpy as np
V = 48.0
ok = True
def verdict(name, cond, txt):
    global ok; ok &= bool(cond); print(f"{'PASS' if cond else 'FAIL'}  {name}: {txt}")

# SOA of one CSD19532Q5B read off figure 10 (25 C case) at 48 V: 1 ms 4.5 A, 10 ms 1.6 A, DC 0.57 A
def soa(t, tc):
    i = 4.5 * (t / 1e-3) ** (np.log(1.6 / 4.5) / np.log(10)) if t < 0.1 else 0.57
    return max(i, 0.57) * (150 - tc) / 125

# 1. dv/dt start-up: gate source 10/16/22 uA into C80 (+-10 %), bus 8 x 47 uF (+-20 %) + MLCC, 0.1 A of housekeeping load
for tag, ig, cg, cb in (("typical", 16e-6, 47e-9, 376e-6), ("worst", 22e-6, 42.3e-9, 451e-6)):
    dt, vo, vg, t, E, pk, ipk = 1e-5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    C = cb + 13.2e-6 * 0.6 + 6e-6
    while vo < V - 0.1 and t < 1:
        vg += ig / cg * dt                              # source follower: the output tracks the gate ramp
        i = C * ig / cg + (0.1 if vo > 9 else 0.0)
        vo = min(vo + ig / cg * dt, V); t += dt
        p = (V - vo) * i; E += p * dt; pk = max(pk, p); ipk = max(ipk, i)
    verdict(f"start-up, {tag}", ipk < soa(1.0, 50), f"{ipk:.2f} A inrush, {t*1e3:.0f} ms, {pk:.1f} W peak, {E:.2f} J; one FET allows {soa(1.0, 50):.2f} A DC at 48 V, 50 C case")
    verdict(f"fault timer, {tag}", pk < 0.7 * 120, f"{pk:.0f} W stays under the 120 W power limit, so the timer never runs")

# 2. short at the output: power limit 120 W for the timer time, current from the datasheet spread (51..120 uA, C +-10 %)
Rs, Rp = 2e-3, 24e3
Plim = Rp / (1.3e5 * Rs) + 1.18e-3 * V / Rs
for tag, ctm, it in (("typical", 10e-9, 85e-6), ("slowest timer", 11e-9, 51e-6)):
    tf = ctm * 4 / it
    for tc in (25, 75):
        m = soa(tf, tc) / (Plim / V)
        verdict(f"short, {tag}, case {tc} C", m >= (1.3 if tag == "typical" else 1.0), f"{Plim:.0f} W = {Plim/V:.2f} A for {tf*1e3:.2f} ms; SOA {soa(tf, tc):.2f} A, margin {m:.2f}")
old = (20e3 / (1.3e5 * Rs) + 1.18e-3 * V / Rs) / V
print(f"      (rev A: {old:.2f} A for {100e-9*4/85e-6*1e3:.1f} ms, SOA {soa(100e-9*4/85e-6, 75):.2f} A at 75 C: outside)")

# 3. ripple in each capacitor bank, 15 A RMS SVPWM, worst modulation, frequency domain
def bank(fsw, m, phi, n=8, c=47e-6, esr=36e-3, cml=6 * 2.2e-6 * 0.5):
    N, per = 4096, 40; tot = np.zeros(N // 2 + 1)
    t = (np.arange(N) + 0.5) / N; tri = np.abs(2 * t - 1)
    for k in range(per):
        th = 2 * np.pi * k / per; v = m / 2 * np.cos(th - np.array([0, 1, 2]) * 2 * np.pi / 3) * (2 / np.sqrt(3))
        v = v - (v.max() + v.min()) / 2; i = 15 * np.sqrt(2) * np.cos(th - phi - np.array([0, 1, 2]) * 2 * np.pi / 3)
        idc = sum(np.where(tri < 0.5 + v[j], i[j], 0) for j in range(3)); X = np.fft.rfft(idc) / N; tot += 2 * np.abs(X) ** 2 / per
    f = np.arange(N // 2 + 1) * fsw; w = 2 * np.pi * np.maximum(f, 1)
    zh = (esr + 1 / (1j * w * c) + 1j * w * 5e-9) / n; zm = 1 / (1j * w * cml) + 0.5e-3 + 1j * w * 0.3e-9
    h = np.abs(zm / (zm + zh)) ** 2; tot[0] = 0
    return np.sqrt((tot * h).sum()) / n, np.sqrt(tot.sum())
for fsw in (20e3, 40e3):
    each, total = max((bank(fsw, m, phi) for m in np.arange(0.2, 1.01, 0.1) for phi in (0, 0.45)), key=lambda r: r[0])
    verdict(f"ripple at {fsw/1e3:.0f} kHz", each < 1.7 * 0.8, f"{total:.1f} A RMS total, {each:.2f} A per hybrid capacitor, rated 1.7 A at 100 kHz (0.8 allowed for frequency, assumed)")

# 4. surge at J1: 1 uH + 50 mOhm source, 20 us step. TVS worst case (58.9 V max breakdown, 77.4 V at 64.7 A) on VIN; Q7 passes at
#    most the LM5069 current limit (31 A max) into the bus capacitors. Limits: 100 V on VIN (Q7, LM5069), 80 V on VBUS (DRV8353 VM).
Rt = (77.4 - 58.9) / 64.7
for vs in (60, 80, 100):
    i, v, vb, pk, C, dt = 0.0, V, V, 0.0, 0.1e-6, 1e-9
    for k in range(20000):
        it = max(0.0, (v - 58.9) / Rt); iq = min(31.0, max(0.0, (v - vb) / 7e-3 * 0.05 if v > vb else 0.0))
        i = max(0.0, i + (vs - v - 0.05 * i) / 1e-6 * dt); v += (i - it - iq) / C * dt; vb += iq / 300e-6 * dt; pk = max(pk, v)
    verdict(f"surge {vs} V", pk < 100 and vb < 80, f"VIN {pk:.1f} V, {max(0, (pk-58.9)/Rt):.0f} A in the TVS; VBUS {vb:.1f} V")

# 5. regeneration into the bus alone (supply blocks): how much energy brings 48 V to the 57 V trip
E = 0.5 * 390e-6 * (57**2 - 48**2)
print(f"INFO  regeneration: the bus absorbs only {E:.2f} J from 48 to 57 V, e.g. a 6e-5 kg m2 rotor from {np.sqrt(2*E/6e-5)*60/2/np.pi:.0f} rpm. "
      "Firmware fades braking torque from 52 to 54 V; fit an external brake chopper for bigger loads.")
# 6. reverse-polarity FETs Q11/Q12: gate drive over the supply range, loss, and the reverse voltage. Only valid with VBUS discharged:
# a charged bus feeds VIN through the body diodes of Q7/Q9 and keeps Q11/Q12 on, so a reversal is then NOT blocked
for vin in (18, 24, 48):
    vgs = min(vin, 14.25); verdict(f"reverse FETs on at {vin} V", 8 <= vgs <= 15.75, f"VGS {vgs:.1f} V min (15 V zener, +-20 V allowed)")
idc = 15.9; verdict("reverse FET loss", (idc / 2) ** 2 * 4.9e-3 * 1.7 < 1.0, f"{(idc/2)**2*4.9e-3*1.7:.2f} W in each at {idc} A")
verdict("reversed supply, bus discharged", 48 < 0.8 * 100, "VDS = 48 V, FET rated 100 V, gate held at 0 V by R60 and D7")
print("INFO  R60 x gate charge: turn-on takes about", round(47e3 * 2 * 4.8e-9 * 1e3 * 1.2, 1), "ms; until then the current runs in the body diodes, inside the LM5069's 7 ms start delay.")
print("ALL PASS" if ok else "SOME CHECKS FAILED")
