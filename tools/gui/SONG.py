#!/usr/bin/env python3
"""
Beluga sound generator for DFPlayer Mini.

Creates 8 tones as WAV, then converts them to MP3 (needs ffmpeg).
Output:  ./MP3/0001.mp3 ... 0008.mp3   <- copy the whole MP3 folder to the SD card (FAT32)

Install:  pip install numpy
          ffmpeg must be on PATH for MP3 conversion (WAV files are still made without it)
Run:      python make_beluga_sounds.py
"""
import os
import shutil
import subprocess
import wave

import numpy as np

SR = 44100            # sample rate
OUT_DIR = "MP3"
WAV_DIR = "wav_src"

# note frequencies (Hz)
C5, E5, G5 = 523.25, 659.25, 783.99
A5 = 880.00
D6 = 1174.66
E6 = 1318.51
G6 = 1567.98
F5S = 739.99   # F#5
B5 = 987.77


def tone(freq, ms, fade_ms=12, decay=False, harmonics=True):
    """One sine note with fade in/out. decay=True adds a natural fade-out tail."""
    n = int(SR * ms / 1000)
    t = np.arange(n) / SR
    w = np.sin(2 * np.pi * freq * t)
    if harmonics:  # a little 2nd harmonic = softer, bell-like, less 'electronic'
        w += 0.25 * np.sin(2 * np.pi * freq * 2 * t)
        w /= 1.25
    env = np.ones(n)
    f = min(int(SR * fade_ms / 1000), n // 2)
    env[:f] = np.linspace(0, 1, f)
    env[-f:] = np.linspace(1, 0, f)
    if decay:
        env *= np.exp(-3.0 * t / (ms / 1000))
    return w * env


def silence(ms):
    return np.zeros(int(SR * ms / 1000))


def seq(*parts):
    return np.concatenate(parts)


def normalize(x, peak_db):
    peak = 10 ** (peak_db / 20)
    m = np.max(np.abs(x))
    return x / m * peak if m > 0 else x


def two_tone_alarm(f1, f2, step_ms, total_ms):
    parts = []
    t = 0
    use1 = True
    while t < total_ms:
        parts.append(tone(f1 if use1 else f2, step_ms, fade_ms=4, harmonics=False))
        use1 = not use1
        t += step_ms
    return seq(*parts)


# track number -> (name, waveform, peak dB)
SOUNDS = {
    1: ("touch",      tone(G6, 40, fade_ms=5), -6),
    2: ("complete",   seq(tone(C5, 120), tone(E5, 120), tone(G5, 450, decay=True)), -3),
    3: ("power_on",   seq(tone(C5, 150), tone(G5, 350, decay=True)), -3),
    4: ("shutdown",   seq(tone(G5, 150), tone(C5, 350, decay=True)), -3),
    5: ("attention",  seq(tone(A5, 150), silence(100), tone(A5, 150)), -3),
    6: ("warning",    seq(tone(B5, 200), tone(F5S, 350, decay=True)), -2),
    7: ("error",      seq(*[seq(tone(E6, 80, fade_ms=4), silence(80)) for _ in range(3)], silence(600)), -1),
    8: ("critical",   two_tone_alarm(1000, 1500, 100, 1500), -1),
}


def write_wav(path, x):
    pcm = (np.clip(x, -1, 1) * 32767).astype(np.int16)
    with wave.open(path, "wb") as f:
        f.setnchannels(1)
        f.setsampwidth(2)
        f.setframerate(SR)
        f.writeframes(pcm.tobytes())


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(WAV_DIR, exist_ok=True)
    have_ffmpeg = shutil.which("ffmpeg") is not None
    if not have_ffmpeg:
        print("ffmpeg not found - writing WAV only (see wav_src/). Install ffmpeg to get MP3.")

    for num, (name, wave_data, peak_db) in SOUNDS.items():
        wav_path = os.path.join(WAV_DIR, f"{num:04d}_{name}.wav")
        write_wav(wav_path, normalize(wave_data, peak_db))
        if have_ffmpeg:
            mp3_path = os.path.join(OUT_DIR, f"{num:04d}.mp3")
            subprocess.run(
                ["ffmpeg", "-y", "-loglevel", "error", "-i", wav_path,
                 "-ar", "44100", "-ac", "1", "-b:a", "192k", mp3_path],
                check=True,
            )
            print(f"{mp3_path}  <- {name}")
        else:
            print(f"{wav_path}  <- {name}")

    print("\nDone. Copy the 'MP3' folder to the root of the FAT32 SD card.")


if __name__ == "__main__":
    main()