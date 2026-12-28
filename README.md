# Real-Time Audio FIR Filter on Renesas RA6E2 (`FIR_MCU`)

Fixed-point **129-tap Q1.15 stereo low-pass FIR** audio processing firmware for the **Renesas RA6E2 (Arm Cortex-M33)** microcontroller, paired with an automated **Python host pipeline** for filter design, Q1.15 golden-reference verification, CRC-16-protected binary UART streaming, and spectral/SNR benchmarking.

This module implements **Build F (FIR filter)** of the joint project [*Edge Speech Enhancement on the Renesas RA6E2: Hardware Timing, Serial Transport, and Waveform Fidelity*](https://github.com/Ajay-GIT06/MCU-Audio-Processing-using-TinyML) by **Aryan Varma** (FIR filter) and **Krishnamrut Ajay Eyunni** (TinyML filters).

---

## Features

- **Deterministic Fixed-Point DSP Kernel (`firmware/fir_filter.c`)**
  - 129-tap odd-length symmetric Hamming-windowed low-pass FIR ($f_c = 4.5\text{ kHz}$ at $48\text{ kHz}$ stereo PCM16).
  - Independent per-channel 129-sample circular delay histories (`516 B` total history) sharing a `258 B` `Q1.15` coefficient table (`coefficients.h`).
  - `int64_t` multiply-accumulate (`129` MACs/channel-sample, `16,512` MACs per 64-frame stereo packet) to eliminate intermediate overflow.
  - Round-to-nearest (ties away from zero) via $\mathrm{sgn}(a)\lfloor(|a| + 2^{14})/2^{15}\rfloor$ and saturation to $[-32768, 32767]$.
  - Exact linear-phase group delay of `64` samples ($1.333\text{ ms}$ per channel at $48\text{ kHz}$).

- **Reliable Binary UART Framing (`firmware/protocol.c`, `host/uart_protocol.py`)**
  - Full-duplex virtual COM port over the on-board SEGGER J-Link bridge (`SCI0`, 8N1, tested at `460,800` baud).
  - `269`-byte frames: `0x5A 0xA5` magic sync, packed `11`-byte header, `256`-byte stereo PCM16 payload (`64` frames), and trailing **CRC-16-CCITT** (`0x1021`, init `0xFFFF`).
  - FSP RX callback writes into a `1,024`-byte ring buffer; foreground validates packet length and CRC before modifying DSP state, replying with filtered audio (`ACK`) under stop-and-wait (`W1`) flow control with automatic retry.

- **Automated Host Toolchain (`run_pipeline.py`, `host/`)**
  - Ingests external WAV files (resampling/normalizing to target rate & channels) or generates synthetic test signals (two-tone, impulse).
  - Designs & quantizes Q1.15 FIR taps and auto-exports both `firmware/coefficients.h` and `data/coefficients_q15.txt`.
  - Runs a matching `int64` Python oracle for software-reference convolution and SHA-256 tracking.
  - Streams audio to the MCU with per-packet RTT telemetry (`timing.json`) and generates waveform, Welch PSD, SNR, and sub-band error-reduction reports.

---

## Architecture & Signal Flow

```text
Host PC (Python)                                   Renesas RA6E2 MCU (C / FSP)
────────────────                                   ───────────────────────────
input.wav / synthetic                              SCI0 RX Callback -> 1,024 B Ring Buffer
  └─> audio_preprocessor.py -> noisy_input.pcm               │
  └─> filter_designer.py    -> coefficients.h      poll_and_parse_packet() (0x5A 0xA5 + CRC-16)
                            -> coefficients_q15.txt          │
  └─> fir_oracle_reference.py -> reference_output  audio_stream_manager_process_packet()
  └─> stream_runner.py ─────(269 B UART @ 460k)───>   └─> fir_filter_process() (2ch × 129-tap Q1.15)
                       <────(269 B ACK  @ 460k)────   └─> protocol_build_packet() + CRC-16
  └─> audio_evaluator.py -> mcu_output.wav, PSD plot
  └─> generate_benchmarks.py -> Markdown tables
```

---

## Project Structure

```text
FIR_MCU_clean/
├── firmware/                          # Renesas RA6E2 C/H sources (flat includes)
│   ├── main.c                         # FSP hal_entry(), packet parser loop
│   ├── audio_stream_manager.c / .h    # Coordinates protocol, FIR engine & timing stats
│   ├── fir_filter.c / .h              # Q1.15 direct-form circular-buffer FIR kernel
│   ├── protocol.c / .h                # 269 B binary framing & CRC-16-CCITT
│   ├── bsp_uart.c / .h                # FSP UART HAL wrapper & RX ring buffer
│   ├── bsp_timer.c / .h               # Microsecond profiling timer wrapper
│   └── coefficients.h                 # Auto-generated Q1.15 FIR taps (129 taps)
│
├── host/                              # PC-side Python toolchain (CWD-independent)
│   ├── audio_preprocessor.py          # WAV ingestion, resampling, synthetic signals
│   ├── filter_designer.py             # Hamming FIR design, Q1.15 export & plot
│   ├── fir_oracle_reference.py        # Bit-exact int64 reference FIR model
│   ├── stream_runner.py               # Stop-and-wait UART streamer & RTT logger
│   ├── uart_protocol.py               # Packet serialization, sync & CRC-16
│   ├── audio_evaluator.py             # Parity check, SNR, waveform & Welch PSD plot
│   └── generate_benchmarks.py         # Sub-band, click, latency & budget tables
│
├── data/                              # Input & generated intermediate artifacts
│   ├── input.wav
│   ├── coefficients_q15.txt
│   ├── noisy_input.pcm / .wav / _meta.json
│   └── reference_output.pcm / .wav / _meta.json
│
├── results/                           # Saved hardware capture outputs & plots
│   ├── actual_mcu_waveform_and_spectrum.png
│   ├── input.wav
│   └── mcu_output.wav
│
├── docs/
│   ├── file_explanations.txt
│   └── procedure.txt                  # Manual step-by-step CLI runbook
│
├── run_pipeline.py                    # End-to-end pipeline entry point
└── requirements.txt                   # numpy, scipy, matplotlib, pyserial
```

---

## Hardware & Protocol Summary

- **Board / MCU:** Renesas QuickConnect Beginners Kit V2.0 (`BGK-RA6E2`) carrying the `R7FA6E2BB3CFM` (Arm Cortex-M33, 256 KiB Flash, 40 KiB SRAM).
- **Serial Link:** On-board SEGGER J-Link virtual COM port bridged to `SCI0`, configured via Renesas FSP UART HAL at **460,800 baud (8N1)**.

### Binary Packet Layout (269 bytes for `DATA` / `ACK`)

| Byte Offsets | Size (B) | Field | Description |
|---:|---:|---|---|
| `0–1` | 2 | Sync | Magic word `0x5A`, `0xA5` |
| `2` | 1 | Version | Protocol version (`0x01`) |
| `3` | 1 | Message type | `0x01` `DATA`, `0x02` `RESET`, `0x03` `ACK`, `0xFF` `ERROR` |
| `4` | 1 | Stream ID | Active stream identifier |
| `5–6` | 2 | Sequence | Chunk sequence number (`uint16_t`, LE) |
| `7–8` | 2 | Frame count | Audio frames in payload (`64` for full block) |
| `9–10` | 2 | Payload length | Byte count (`256` = 64 frames × 2 ch × 2 B) |
| `11–266` | 256 | PCM payload | Interleaved signed 16-bit LE PCM samples |
| `267–268` | 2 | CRC-16 | CRC-16-CCITT (`0x1021`, seed `0xFFFF`) over header + payload |

---

## Getting Started

### 1. Install Python dependencies
```bash
pip install -r requirements.txt
```

### 2. Run the automated pipeline
All scripts resolve `data/`, `firmware/`, and `results/` relative to the repository root, so they can be run from any working directory:

```bash
# Full hardware-in-the-loop run (external WAV)
python run_pipeline.py --mode external --input-wav data/input.wav \
  --rate 48000 --channels 2 --taps 129 --cutoff 4500 \
  --port COM13 --baud 460800 --block-frames 64

# PC-only simulation (no MCU attached)
python run_pipeline.py --mode synthetic-two-tone --skip-mcu
```

### 3. Manual step-by-step commands
See [docs/procedure.txt](docs/procedure.txt) for individual stage commands (preprocessing, oracle generation, UART streaming, evaluation, and `generate_benchmarks.py` table export).

---

## Verified Hardware Results (Build F)

All measurements below are from the report [*Edge Speech Enhancement on the Renesas RA6E2*](https://github.com/Ajay-GIT06/MCU-Audio-Processing-using-TinyML) using the `Hello` speech recording (16 kHz mono resampled to 48 kHz dual-mono, 1.58 s clip, mixed with a 6 kHz whistle).

### Transport & Capture Integrity (`W1`, 460,800 baud)
| Metric | Value |
|---|---:|
| Audio frames exchanged | `75,840` (`1,185` packets × `64` frames; `151,680` returned samples) |
| Serial retries | `0` |
| Host elapsed time | `38.835 s` (`24.579×` real-time clip length) |
| Sustained frame throughput | `1,952.9 frames/s` |
| Packet RTT (mean / P95 / max) | `32.474 / 35.630 / 44.734 ms` |

### Filtering Performance & Oracle Parity (Channel 0)
| Metric | Value | Notes |
|---|---:|---|
| 6 kHz whistle drop (PSD bin) | **`76.22 dB`** | `-52.13` → `-128.35 dBFS/Hz` |
| 6 kHz peak drop (5,950–6,050 Hz) | **`75.51 dB`** | Archived peak band measurement |
| Clean-reference SNR (`Hello`, voiced `[8000, 17285)`) | **`9.9961` → `13.2939 dB`** | **`+3.2978 dB` gain** (aligned `y[3n + 64]` vs. `s[n]`) |
| Waveform correlation vs. software oracle | `1.000000` | Over `75,840` channel-0 samples |
| Sub-band parity vs. software oracle | `51.406–60.150 dB` | Across all 6 bands (`0–8 kHz`) |
| Full-clip parity | `99.9998%` | `56.6687 dB` parity vs. software FIR |
| Output level (`rms_fs` / `peak_fs` / `rail_samples`) | `0.0406` / `0.4479` / `0` | Zero clipping |

> **Note on archived capture parity:** On the archived hardware run analyzed in the report, channel-0 integer samples differed from the archived software reference by `-20` to `+11` counts (`σ = 1.95`, `44,742 / 75,840` samples). Regression analysis showed a symmetric 129-tap, 4.5 kHz filter fitted to the board output matched within 1 count (`σ = 0.22`, `-76.45 dB` at 6 kHz vs. `-60.17 dB` for the archived coefficients), indicating the flashed tap array differed slightly from the archived `coefficients.h`. Rebuilding and re-flashing from the current source resolves bit-exact verification.

### Context vs. Joint Report TinyML Builds
Fixed linear filtering excels at predictable **out-of-band** interference (e.g., `75.5–76.2 dB` rejection of a 6 kHz whistle above the `4.5 kHz` cutoff) with constant linear phase, whereas it cannot separate noise overlapping speech frequencies (`0.3–3.4 kHz`). In the companion TinyML builds evaluated on a 2 s environmental-noise mixture (16 kHz mono, 200 MHz, 2-credit UART pipeline), the INT8 MLP (**A**) achieved `+3.31 dB` (`53.31%` error reduction, `4.140 ms` max/hop) and the 24-unit INT8 GRU (**B**) achieved `+4.71 dB` (`66.18%` error reduction, `3.351 ms` max/hop within a `16 ms` deadline).

---

## Saved Output Preview

![Board FIR channel 0 time-domain waveform and Welch PSD comparison](results/actual_mcu_waveform_and_spectrum.png)

---

## Resume Blurb

**Real-Time Audio FIR Filter on Renesas RA6E2 MCU** | *C, Python, Renesas FSP, UART, NumPy/SciPy*
- Implemented a dual-channel **129-tap Q1.15 fixed-point FIR low-pass filter** (`48 kHz` stereo PCM16, `4.5 kHz` cutoff, `1.333 ms` linear-phase group delay) in C on a **Renesas RA6E2 (Arm Cortex-M33)** using circular delay lines, `64`-bit accumulators, ties-away-from-zero rounding, and saturation (`0` rail samples).
- Designed a **CRC-16-CCITT** protected binary UART streaming protocol (`269 B` frames, `0x5A 0xA5` sync, ring-buffered RX callback, stop-and-wait ARQ at `460,800` baud), transferring `1,185` packets (`75,840` stereo frames) with **0 retries** and `32.47 ms` mean RTT.
- Built an automated Python DSP design, oracle verification, and benchmarking pipeline; achieved **`76.22 dB`** attenuation of a `6 kHz` whistle (`75.51 dB` band peak), **`+3.30 dB`** clean-reference SNR gain, and **`99.9998%` parity** (`r = 1.000000`) against the software reference in a joint FIR vs. TinyML speech-enhancement study.
