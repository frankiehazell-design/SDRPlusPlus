# ft8_lib (vendored)

FT8/FT4 encoder and decoder core from https://github.com/kgoba/ft8_lib (MIT licence, see LICENSE), files from
`ft8/` at master, downloaded 16 December 2026.

Changes for SDR++ (MSVC):
- `decode.c`: the variable-length array `s2[n_tones]` in `ft8_decode_multi_symbols` is a fixed `s2[1 << 9]`.
- `message.c`: a local `stpcpy`, which MSVC lacks.
