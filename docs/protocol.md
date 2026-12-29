# The Moonlight link, as far as it is known

What goes over the air between a Walksnail Moonlight VTX and its receiver, as needed by open-avatar, the unofficial open source video receiver for DJI Goggles 3.

Most of it comes from recordings of the author's own VRX and VTXs, made in December 2026 and checked by running the link from the goggles. The waveform was first described by [mh1412](https://github.com/mh1412/Artosyn-Reverse-Engineering), the settings' framing and the pairing by [Fire18Parrot](https://github.com/Fire18Parrot/AVATAR-OPENRF). What is only a guess is marked *(inferred)*.

The device numbers here are made up: `19 02 12 34` stands for the receiver, `19 02 ab cd` for the VTX.

## The rhythm

The receiver is the master. It sends a short call, the *beacon*, on its own clock, and the VTX places its burst behind it.

| | 20 MHz | 40 MHz |
| --- | --- | --- |
| Cycle | 7,163.05 µs | 6,968.8 µs |
| VTX's burst | 4 banks of 24 rows (OFDM symbols) | the same at twice the bandwidth |
| Video at 64-QAM | up to 24 Mbit/s | up to 49 Mbit/s |

After a beacon the VTX goes on for about 1.8 s without hearing another one.

## The VTX's burst

- OFDM with 2,048 tones; 1,728 of them are used in a row, 1,536 carry data and the others are pilots.
- Error correction: the LDPC code of IEEE 802.16e, rate 1/2, z = 96, with row 5's checks inverted. Each bank is whitened with a scrambler that starts at 5097.
- The VTX starts slowly and steps up when the receiver asks for it:

| Step | Words a burst (20 MHz) | |
| --- | --- | --- |
| BPSK, each row twice | 16 | first answers |
| QPSK | 64 | |
| 16-QAM | 128 | |
| 64-QAM | 192 | 384 at 40 MHz |

- A bank holds records: an 8-byte head with a sequence number and a length in units of 32 bytes, then messages, then a piece of the H.265 stream.
- At 40 MHz the order of the bits on the air follows a regular rule, described in `include/ml_wide_host.h`.

## The VTX's messages

A length (16 bits, twice), then a frame `ff 5a 0f`, length, checksum, payload, checksum. The payload's first byte says what it is.

**`01`, the link record:**

```
01 08 02  19 02 12 34  19 02 ab cd ...   I am ab cd, bound to 12 34, and look for it
01 d4 ..  19 02 12 34  19 02 ab cd ...   linked
01 59 02  ff ff ff ff  19 02 ab cd ...   pairing: my button was pressed, to anyone
01 58 02  19 02 12 34  19 02 ab cd ...   pairing: 12 34 has answered
```

**`20 42`, the flight controller's data:** a stream of MSP bytes that may be cut anywhere. With Betaflight 4.5.1 it holds MSP v1 answers (status, version) and MSP v2 DisplayPort with the whole 53 x 20 screen, about nine times a second. Reader: `include/ml_osd.h`.

**Other `20 xx`:** answers to settings, and reports such as temperature and supply voltage. Reader: `include/ml_ctl.h`.

## The beacon

About 940 µs long, 5.6 MS/s, FFT 512, 432 tones, its centre some 2.5 MHz above the video's. A start part, two training symbols, six data symbols. Every ninth tone is empty. The tones' signs come from the sequence x¹¹ + x² + 1.

The start part is sent as measured (`dsp/moonlight/preamble.npy`); its rule is not known.

Its message has 36 bytes, protected by the 802.16e code with z = 24, rate 1/2, with inverted check bits:

| Byte | Waiting | Linked | Meaning |
| --- | --- | --- | --- |
| 2, 3 | `1f 48` | `16 c8` | flags |
| 4 | | | counter in bits 3 to 7; **bit 0: pairing** |
| 5 | `01` | counts down in its upper half | after an event |
| 6 | `02` | `01` | link state |
| 7 | `07` | `02`, `03`, `04` | what the VTX is to send: QPSK, 16-QAM, 64-QAM. The upper five bits are a countdown (see below) |
| 8 to 10 | | | channel and width. Byte 10: `41` for 20 MHz, `d1` for 40 MHz |
| 11, 12 | `00 00` | changes | the receiver's measure of the signal *(inferred)* |
| 14 to 20 | `80 06 02 19 02 12 34` | the same | the receiver's number. Byte 16 is `04` at 40 MHz |
| 21 to 24 | `ff ff ff ff` | `19 02 ab cd` | the VTX that is called |
| 25 on | `23` and a clock in µs | empty, or a piece of an order | |

## Linking

| Cycle after the VTX is first named | The receiver sends | The VTX, some 7 cycles later |
| --- | --- | --- |
| before | waiting call | `01 08` in BPSK |
| 0 | its number | `01 d4` |
| 6 | state 02 | QPSK |
| 14 | the linked layout | |
| 59 | state 03 | 16-QAM |
| 86 | state 04 | 64-QAM, video |

`dsp/moonlight/link_seq.py` and `include/ml_link.h` are this machine. It reproduces all 1,274 cycles of a recorded link byte for byte. No challenge and answer was found: neither side repeats anything that the other one made up.

**Called by a wrong number, a VTX links all the same, but none of its video can be read.** So its number has to be read from the link record first.

## Pairing

| | The receiver | The VTX |
| --- | --- | --- |
| A, B | waiting call with the pairing bit, nobody named | answers with its number, and with `ff ff ff ff` for the receiver if its button was pressed |
| C | names it, still with the pairing bit | stores the receiver's number and restarts |
| D | waiting call without the bit | comes back within 2 to 11 s |
| E | links as usual | video |

A VTX that knows the receiver already answers in A too, naming it. In C it does not restart. If its button is pressed then, it falls silent and answers only calls with the pairing bit.

## Changing the channel or the width

The new value goes into bytes 8 to 10 together with a countdown in the upper five bits of byte 7, which starts at 6. A linked VTX changes when it has seen 3. Without the countdown it does not change. After a change of width it drops the link and waits to be called again.

## Orders to the VTX

Camera settings (`20 1c`) and system settings such as power (`20 0d`) travel in the beacon from byte 25 on, ten bytes at a time. The VTX answers with a copy. The frames, the known values and the limits are in `include/ml_ctl.h` and `include/ml_channel.h`.

**The VTX stores what it is sent and does not check it.** Send only values that are known, and never the orders that format or reset it.

## Not known

- The meaning of most of the flag bytes, and whether the VTX looks at them.
- The rule behind the beacon's start part.
- Whether a VTX accepts any receiver number, or only those of a certain range.
