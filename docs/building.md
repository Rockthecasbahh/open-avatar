# Building and testing

For open-avatar, the unofficial open source video receiver for DJI Goggles 3.

For Goggles N3 see the separate [offline menu and video tests](n3.md).
They do not build a receiver.

## The mod

tinkerglass builds it. Put this repository into a tinkerglass checkout as `mods-external/avatar`, or point `tg` at it:

```sh
pnpm tg dev pack --dir=/path/to/open-avatar      # writes out/tinkerglass-mod.zip
pnpm tg dev push avatar --preview                # from mods-external/avatar: into the goggles' memory, until they are switched off
pnpm tg dev push avatar --confirm=HASH
```

Close OPEN AVATAR on the goggles before you push. A warning that the code is over tinkerglass's 3 MB size budget is known; the mod installs all the same.

On the goggles, `avatar_session --dry [--seconds=N]` runs a session **with the transmitter off**. Without `--dry`, and whenever OPEN AVATAR is chosen in Select Aircraft, a session transmits.

## Tests on a PC

They need neither goggles nor recordings.

```sh
TINKERGLASS=/path/to/tinkerglass sh test/run.sh              # settings, pairing, width, rate, channel choice, the beacon, the menu
sudo TINKERGLASS=/path/to/tinkerglass bash test/session_sim.sh   # whole sessions; Linux with /dev/uinput
```

- `run.sh` needs a C compiler, and Python 3 with numpy and scipy for the beacon's check. The menu's screens are written to `build/test/screens`; `test/screens.py` makes a picture of them.
- The two example pictures in the README are drawn by `test/examples.c` and laid over photos by `test/examples.py`, which needs Pillow. The three photos themselves are not in the repository; [THIRD-PARTY-NOTICES](../THIRD-PARTY-NOTICES) says where they are from.
- `session_sim.sh` builds the real session program, and runs it against a pretended receiver, DJI interface and joystick. Each part has a chroot of its own below `/tmp`. The programs are linked statically.

## What is in `assets/`, and where it comes from

Every binary file there is built from this repository. `make_assets.py` builds the radio's programs and tables again and compares them byte for byte with the committed ones (the tables' samples may differ in the last digit with another numpy):

```sh
python3 dsp/moonlight/make_assets.py             # compares; --write puts the new ones into assets/
```

It needs Linux, a C compiler, numpy and scipy.

| File | What it is | Made by |
| --- | --- | --- |
| `fpvos_dsp_boot.bin`, `fpvos_dsp.bin` | first program of the radio's DSP | `dsp/ceva/build_fpvos_dsp.py` |
| `ml_burst_boot.bin`, `ml_burst4.bin` | the Moonlight receiver for the DSP, 20 MHz | `dsp/moonlight/ml_dsp_build.py` |
| `ml_burst4w.bin` | the same for 40 MHz | `dsp/moonlight/ml_dsp_build.py --wide` |
| `ml_cells*.bin`, `ml_desc.bin` | which value of a row belongs to which code word, for each modulation | `dsp/moonlight/make_assets.py` |
| `ml_tables.bin` | what the goggles need to make their beacon | `dsp/moonlight/ml_tables.py` |
| `logo_*.rgba`, `*.tgf` | logo and lettering | `brand/gen_brand.py TINKERGLASS` |

`fpvos_ap.bin` and `fpvos_l1c_standalone.bin`, the programs of the radio's two processors, are compiled with the mod from `dsp/m7/`.

`dsp/moonlight/preamble.npy` is measured, not computed: the first 776 samples of a beacon, averaged over 700 bursts recorded from the author's own VRX. The rule behind them is not known.

## Releases

Raise `version` in `mod.json`, then push a tag with the same number: `v1.2.3` for `1.2.3`. The workflow in `.github/workflows/ci.yml` tests, builds and publishes `tinkerglass-mod.zip`. tinkerglass finds the repository by its topic `tinkerglass-mod`.
