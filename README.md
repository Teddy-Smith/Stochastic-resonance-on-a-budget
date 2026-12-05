# Stochastic resonance on a budget

A minimal, single-file implementation of a **bistable receiver for demonstrating stochastic
resonance (SR)** using nothing but a USB sound card and one 3.5 mm audio cable.

The signal and the noise are generated in software, played out through the sound card, looped
back into its own microphone input, and thresholded with hysteresis — a Schmitt trigger written
in code rather than built from a 74HC14. See the companion paper for the physics.

## Requirements

* Windows (the audio layer uses the built-in `winmm` API; no external libraries)
* Any USB sound card with **separate** headphone and microphone sockets
* One 3.5 mm male-to-male audio cable
* A C++17 compiler (MinGW-w64, MSVC, or any g++)

No Python, no PortAudio, no dependencies of any kind.

## Build

```
g++ -O2 -std=c++17 sr_soft.cpp -o sr_soft.exe -lwinmm
```

The resulting `sr_soft.exe` is self-contained (add `-static` if you want to copy it to machines
without the MinGW runtime).

## Wiring

Plug one end of the cable into the **headphone** socket and the other end into the **microphone**
socket of the *same* sound card. That loop is the entire analogue path.

Two things will silently break the measurement:

* **Combined headset sockets.** If the card has a single 3.5 mm hole, a three-pole cable shorts
  the microphone contact to ground and the recording is digital silence.
* **Automatic gain control (AGC).** Turn it off in the Windows input settings, otherwise the
  amplitude calibration is meaningless.

## Quick start

```
sr_soft devices                 # list input/output devices and their indices
sr_soft probe  --dev-in 0       # record 3 s and report the sample statistics
sr_soft gain   --amp 0.15       # measure the loop gain k (written to data/gain.txt)
sr_soft selftest                # full analysis chain on synthetic data; prints PASS
sr_soft run --sigmas 0.08,0.11,0.14,0.18,0.22,0.26,0.32,0.40 --reps 3 --dur 20 --fc 60
```

The last command takes about eight minutes and writes `soft_results.csv`.

Use `--dev-out N --dev-in N` whenever the sound card is not the system default device.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--sigmas` | — | comma-separated noise levels σ (V, at the playback side) |
| `--reps` | 3 | repeats per level |
| `--dur` | 20 | seconds per recording |
| `--fc` | 60 | noise bandwidth (Hz); see note below |
| `--thr` | 0.40 | decision threshold (V, playback side) |
| `--gain` | from `data/gain.txt` | loop gain used to scale the threshold |
| `--out` | `soft_results.csv` | output file |

## Output

```
sigma,rep,snr_db,rate_hz,dwell_med_s
0.080,1,7.76,0.00,nan
0.180,1,7.84,15.35,0.04566
```

* `snr_db` — signal power within ±0.6 Hz of 10 Hz divided by the median background, in dB
* `rate_hz` — mean number of output transitions per second
* `dwell_med_s` — median dwell time; `nan` when the output never switches

## Why the noise bandwidth matters

A bistable system only shows stochastic resonance when its transition rate is comparable to the
signal frequency. With broadband noise the rate is set by the noise bandwidth and is two orders
of magnitude too fast, and the 2f criterion fails. The noise is therefore low-pass filtered to
60 Hz **before** it is played, and the recording is filtered again to remove the microphone's own
broadband noise. Changing `--fc` moves the position of the SR peak.

## Data

`soft_results2.csv` contains the 24 records (8 noise levels × 3 repeats) reported in the paper.

## Citation

If you use this code, please cite the accompanying manuscript (submitted to *Physics Education*).

## Licence

MIT — see `LICENSE`.
