# How it works

A short tour of open-avatar, the unofficial open source video receiver for DJI Goggles 3, for people who want to change it. What goes over the air is in [protocol.md](protocol.md).

## The parts

```
 antennas ── radio chip (Sparrow 2) ───────────── USB ── main processor ── panel
             L1C   tuning, gains, sampling              fpvos_view ml-link   receiver
             DSP   rows to soft values                  avatar_session       menu, settings
             AP    the bridge: timing, USB              avatar.so in DJI's UI
```

| Part | Source | What it does |
| --- | --- | --- |
| Radio, L1C | `dsp/m7/l1c_fpvos.c` | tunes, sets the gains, writes four antennas' samples into a ring |
| Radio, DSP | `dsp/moonlight/` | transforms, equalises and combines the antennas, row by row, and hands out soft values |
| Radio, AP | `dsp/m7/ap_fpvos.c` | the bridge: knows when a burst comes, orders the DSP's jobs, sends the beacon at its time, serves USB |
| Receiver | `service/fpvos_cmd_mllink.c` and `service/ml_*.c` | links with the VTX, corrects errors, cuts out the video, feeds the decoder, tells the VTX what to send |
| Session and menu | `avatar_session.c`, `avatar_menu.c` | takes the radio, starts the receiver, draws the menu, stores settings, gives the radio back |
| In DJI's interface | `preload/` | the row in Select Aircraft, the Betaflight OSD, recording, and a guard that puts DJI's radio back after a crash |

The radio's programs live in its memory only. Leaving open-avatar loads DJI's own firmware again.

## A picture's way

1. The goggles call the VTX every 7.16 ms (6.97 ms at 40 MHz). The VTX answers with a burst of four banks of 24 rows.
2. The DSP turns each row into soft values while the next one is still arriving.
3. The main processor's cores correct the errors (LDPC, rate 1/2) and put the H.265 stream back together. This is the largest piece of work at 50 Mbps.
4. The goggles' hardware decoder makes the picture, and it goes to the panel, which runs at 100 Hz. DJI's software sometimes leaves the panel at 60 Hz; then open-avatar sets it to 100 Hz for the session and puts the old rate back afterwards.

## Keeping the link

- **Rate** (`include/ml_rate.h`, `include/ml_margin.h`): asks for 64-QAM, 16-QAM or QPSK by what gets through and by how many bits had to be put right, so that it goes down before blocks are lost. It gives a slower rate up again when it does not help.
- **Width** (`include/ml_width.h`): links at 20 MHz, asks for 40 MHz, and goes back only if 40 MHz cannot be received.
- **Channel** (`include/ml_channel.h`): judges the link in every cycle and leaves a bad channel within a third of a second. The change falls between two calls, so that no call is missed. If the VTX does not follow, the goggles go back.
- **Being heard** (`include/ml_ear.h`, `include/ml_hear.h`): after an obstacle the VTX may listen a few kHz beside the goggles' carrier. The goggles notice that it repeats itself and try the carriers where it most likely hears them.
- **Which VTX** (`include/ml_ctl.h`): reads the number of the VTX that answers before calling it by name.

These rules are plain C headers without any radio code, and are tested on a PC.

## Across the noise

A Wi-Fi packet covers a part of the band for some rows. Three things keep it from costing the whole block:

- **The antennas are weighed together** (`include/ml_joint.h`): what all four hear of a disturbance is cancelled, as far as its direction differs from the VTX's.
- **Each part of the band is weighed by itself** (`include/ml_part.h`): soft values from a disturbed part count for less, those beside it keep their full worth.
- **A strip of the picture that is lost all the same** is filled from the picture before and moved along with it (`include/ml_pics.h`), so that the rest of the picture stays whole.

## The radio's heat

DJI's radio program measures how hot the amplifiers and the radio chip are, but it is off during a session. So the bridge measures them itself, five times a second, and hands them on with every slot (`heat_*` in `dsp/m7/ap_fpvos.c`, after fpvOS).

| What the pilot sees | Amplifiers | Radio chip |
| --- | --- | --- |
| "Radio hot" in the feed row | from 75 °C | from 85 °C |
| "RADIO OVERHEATING", land now: over the picture for 6 seconds, then for 4 of every 20, and in the feed row all the time | from 80 °C | from 90 °C |

**Open-avatar only warns.** It neither stops the transmitter nor turns it down, however hot the radio gets: in the air a lost picture is the greater danger. fpvOS lowers its power at the temperatures of the second row and stops transmitting 5 °C above them. The warnings' rules are in `include/ml_heat.h` and tested on a PC. If the sensors give nothing, the link goes on, Device Info shows a dash, and the log says that the temperature is not known.

## Rules worth keeping

- The transmitter is off unless a program is told `--live-tx`. A session with `--dry` never gives that order.
- Channels and powers outside the allowed list are refused by the receiver itself, whatever the menu says.
- The VTX stores what it is sent and does not check it. Only values from the known lists are sent, and never the orders to format or to reset it.
- Nothing slow in the menu's thread, and nothing slow between two calls to the VTX.
