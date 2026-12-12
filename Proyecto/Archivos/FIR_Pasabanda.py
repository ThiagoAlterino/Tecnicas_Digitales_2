#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Sat Dec 12 10:10:52 2026

@author: thiago
"""

import numpy as np
from scipy import signal
import matplotlib.pyplot as plt

fs = 25.0          # Frecuencia efectiva del MAX30102 con SMP_AVE_4 (Hz)
num_taps = 51      # Orden N = 50 -> 51 coeficientes
f_low = 0.5        # Corte inferior: 30 BPM (elimina componente DC y deriva)
f_high = 4       # Corte superior: 270 BPM (atenúa ruido de alta frecuencia)

# Cálculo de coeficientes por método de ventana de Hamming
b = signal.firwin(num_taps, [f_low, f_high], pass_zero=False, window='hamming', fs=fs)

# Imprimir arreglo formateado para C (CMSIS-DSP)
print(f"const float32_t fir_ppg_coeffs[{num_taps}] = {{")
for i in range(0, num_taps, 5):
    fila = ", ".join(f"{coef:10.6f}f" for coef in b[i:i+5])
    coma = "," if i + 5 < num_taps else ""
    print(f"    {fila}{coma}")
print("};")

# Graficar respuesta en frecuencia en magnitud (dB)
w, h = signal.freqz(b, worN=2048, fs=fs)
plt.figure(figsize=(8, 4))
plt.plot(w, 20 * np.log10(np.maximum(np.abs(h), 1e-6)))
plt.title("Respuesta en frecuencia FIR Pasa Banda (51 taps, fs = 25 Hz)")
plt.xlabel("Frecuencia [Hz]")
plt.ylabel("Magnitud [dB]")
plt.axvline(f_low, color='r', linestyle='--', label='fc1 = 0.5 Hz')
plt.axvline(f_high, color='g', linestyle='--', label='fc2 = 4.5 Hz')
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()