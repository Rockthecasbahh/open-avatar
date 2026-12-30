<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/open-avatar-logotype-dark.svg">
    <img src="docs/images/open-avatar-logotype.svg" alt="open-avatar" width="460">
  </picture>
</p>

# Open-avatar

**Built on vibes, for good times.**

Unofficial open source video receiver for DJI Goggles 3.

> [!WARNING]
> **This is an alpha build. Use it at your own risk.**
>
> - It has only been tried on a bench, with one pair of goggles and two VTXs of the same model. **It has never been flown.** Do not trust your aircraft, or anyone's safety, to it.
> - It replaces the program in the goggles' radio chip while it runs, and **it transmits on 5.8 GHz**. You are responsible for using only channels and power levels that are legal where you are.
> - VTXs get hot on the bench. Keep air moving over yours.
> - There is no warranty of any kind. See the [license](LICENSE).

## What's Open-avatar

Open-avatar is an unofficial open source video receiver for DJI Goggles 3. It is a mod for [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) that lets the goggles receive a **Walksnail Avatar Moonlight VTX with their own radio and antennas**: no Walksnail VRX, no module, no cable.

You pick **OPEN AVATAR** in the goggles' Select Aircraft menu, like any other aircraft. The mod stops DJI's radio, links with your VTX, shows its picture, and talks back to it, so channel, power and camera settings can be changed from the goggles. When you leave, DJI's radio comes back.

![Four screens: the feed row under the picture, the quick bar, the channel page with the BIND button, and the camera settings](docs/images/screens.png)

*The menu as the test program draws it on a PC, over a stand-in for the picture.*

**What you need**

| | |
| --- | --- |
| Goggles | DJI Goggles 3 with firmware `01.00.1600`. No other goggles and no other firmware. |
| VTX | Walksnail Avatar Moonlight |
| Computer | a browser with WebUSB (Chrome, Edge and similar) and a USB cable |

## How to install it

Nothing is written to DJI's system partition. tinkerglass lives beside DJI's software and falls back to the stock menu when something fails.

> [!IMPORTANT]
> **The official web app cannot install open-avatar yet.** Open-avatar needs a tinkerglass newer than 0.4.0 (its display core from 1.2.0 on), and 0.4.0 is what the web app installs as of December 2026. The version is at the bottom of the web app's page. The [release](https://github.com/Rockthecasbahh/open-avatar/releases) of open-avatar is out, but it needs that newer version. Until then, [build it](#build-it-without-the-web-app).

### With the official tinkerglass web app

Once tinkerglass is new enough:

1. Switch the goggles on and connect them to the computer over USB.
   On Windows, the goggles' *BULK Interface (Interface 4)* needs the WinUSB driver once: install it with [Zadig](https://zadig.akeo.ie).
2. Open the official web app, **[tinkerglass.org/app](https://tinkerglass.org/app/)**, in Chrome or Edge, and click **Connect**.
3. On goggles without tinkerglass, install a first selection of mods. This brings the core that every mod needs.
4. In the Overview open **More**, switch on **Developer mode**, and tick **Show and install untrusted mods**. The tick lasts for this visit only. "Untrusted" means that the tinkerglass project has not reviewed the mod, and that is the case here.
5. Go to **Mods**, **Add or remove mods**, and add open-avatar in one of two ways:
   - paste the address of this repository: `https://github.com/Rockthecasbahh/open-avatar`
   - or choose the file `tinkerglass-mod.zip` from the [releases](https://github.com/Rockthecasbahh/open-avatar/releases).
6. **Preview**, then **Try** (until the goggles are switched off) or **Install** (stays).

If your web app has no **Add or remove mods**, its build does not include the marketplace yet. Use the way below.

open-avatar and the [fpvOS mod](https://github.com/bkleiner/tinkerglass-mod-fpvos) both take over the radio chip and exclude each other: remove that one first.

### Build it without the web app

You need [Node.js](https://nodejs.org) 24 or newer, [pnpm](https://pnpm.io), `adb`, and the Android NDK.

```sh
git clone https://github.com/tinkerglass-org/tinkerglass
cd tinkerglass
git checkout 965db8e                             # the version open-avatar is built and tested with
pnpm install
git clone https://github.com/Rockthecasbahh/open-avatar mods-external/avatar
pnpm tg adb                                      # goggles on and plugged in: switches ADB over USB on
pnpm tg doctor                                   # checks your tools and the goggles
pnpm tg dev push avatar --preview                # builds, and shows what would change
pnpm tg dev push avatar --confirm=HASH           # HASH: from the preview
```

This puts it in the goggles' memory: switch them off and it is gone. Other tinkerglass mods that you do not name in the command are missing until then. For a ZIP that a web app can install, such as the one you start from the same checkout with `pnpm tg web`:

```sh
pnpm tg dev pack --dir=mods-external/avatar      # writes out/tinkerglass-mod.zip
```

[docs/building.md](docs/building.md) explains the tests and how the radio programs in `assets/` are rebuilt from their sources.

## How to operate it

**Bind your VTX, once**

1. Power only the VTX you want to bind. Every other VTX, and the Walksnail VRX if you have one, stays off.
2. In the goggles open **Select Aircraft** and choose **OPEN AVATAR**.
3. Press the joystick, choose **Channel**, then **BIND** at the bottom, and confirm.
4. When the screen says *Press the bind button on the VTX*, press it once.
5. Leave everything powered until **Bound** appears. The menu fades to the picture.

Open-avatar saves every VTX you bind and is meant to recognise it from then on. Details and what to do when it fails: [docs/binding.md](docs/binding.md).

**In use**

| You do | What happens |
| --- | --- |
| Joystick up | Quick bar: scan, channel, mode, ISO, shutter, white balance |
| Press the joystick | Full menu: channels and BIND, settings for camera, display, recording and device, the log |
| Hold Back for 1.5 s, or choose another aircraft | Leaves open-avatar and gives the radio back to DJI |

- **Mode.** *Standard* is 1080p at 60 pictures a second and asks for up to 50 Mbps in a 40 MHz wide channel. *High Frame Rate* is 720p at 100 pictures a second and asks for up to 24 Mbps; **Bitrate** in the settings raises that to 50. With a weak signal the rate goes down by itself.
- **Automatic channel** picks the quietest channel at the start and moves to a better one, together with the VTX, when the link gets bad. Switch it off when others fly near you on fixed channels.
- **FCC mode** is off at first: four channels (5735, 5770, 5805, 5839 MHz) and 25 mW. Switched on, it offers 5660, 5695, 5878 and 5914 MHz too, and more power. Switch it on only where your rules allow it.
- **Betaflight OSD** shows by itself when the flight controller sends one (MSP DisplayPort, HD layout).
- **The row under the picture** shows battery, video rate, delay, VTX status, distance, channel and signal. *SIGNAL LOST* appears there when the link is gone.

## What was achieved so far, and what was tested

**On air**, on a bench at a few metres and at low power, with one pair of Goggles 3 and two Moonlight VTXs. The longest run took about six minutes, the longest at the full rate two. The versions were 0.3 to 0.8.1.

| | Result |
| --- | --- |
| Link without a VRX | The goggles call the VTX, link with it, and hold the link in both directions |
| Picture | 1080p60 on the goggles' panel, which stays at 100 Hz, with all four antennas combined |
| Video rate | up to 46 Mbit/s in the 40 MHz mode on 5695, 5735, 5770, 5839 and 5878 MHz. 5805 MHz was less steady, about 30 Mbit/s on average |
| Delay, camera to panel | about 34 ms at the full rate, by the goggles' own measurement |
| Change of channel in the running picture | 5 of 5 changes held the link in 0.7.2, and again in 0.7.4; the picture was back after 0.02 s or less. In 0.7.3 one change went wrong and cost 7 s of picture; 0.7.4 mends that |
| Automatic change of channel | the picture was back after 0.01 to 0.03 s |
| VTX unplugged and plugged in again | *SIGNAL LOST* after 0.6 s; the picture came back at the full rate, 4 s after the VTX was heard again |
| Binding | a second VTX was bound with its button, and the first one bound again without it |
| Saved VTXs (0.8.0) | two Moonlights, one after the other, without BIND: each was recognised by itself and showed its picture |
| A made-up number (0.8.0) | a Moonlight was bound to a number the goggles had made up, and then to another one |
| Betaflight OSD (0.8.0) | a real flight controller's screen showed on the goggles' panel |
| A disturbed channel (0.8.0) | with another strong transmitter on or near 5770 MHz and the automatic change of channel off, the picture was **not stable**: 7 to 15 Mbit/s, with glitches and stutter |
| 100 pictures a second (0.8.1) | 720p for 100 seconds with the automatic change of channel on: 47 Mbit/s, 99 of 100 pictures shown, 34 ms from the camera to the panel. In 0.8.0 only half of them were shown |
| Settings from the goggles | channel, power, picture size, ISO, shutter and saturation were taken by the VTX |

**With the transmitter off**, on the goggles, with recorded or made-up signals: the menu and settings staying responsive at 50 Mbps.

**On a PC**: 192 checks of the menu and 99 of whole sessions with a pretended receiver, all right in 0.8.1.

## Known issues

As of version 0.8.1.

| Issue | What you can do |
| --- | --- |
| **The official web app cannot install open-avatar yet.** It installs tinkerglass 0.4.0, and open-avatar needs a newer one. | [Build it](#build-it-without-the-web-app) |
| **Interference can still cost picture.** A disturbance across four channels cost 5 seconds in 0.8.0. 0.8.1 goes to a channel farther away at once, which took 0.3 seconds in a simulation of the same case. On air it has only met a short disturbance so far. | Leave the automatic change of channel on, and keep Wi-Fi routers and other video links away |
| **After a lost link** the picture needs about 4 seconds to come back once the VTX is heard again. | |
| **Only two of the four antennas may work after the start**, which means less range. Seen in 3 of about 45 runs with the transmitter off; the cause is not known. | Leave open-avatar and open it again |
| **Two antennas may stay turned down after strong interference.** Seen once, in 0.8.0. | Leave open-avatar and open it again |
| **The delay swings between 29 and 38 ms** at 100 pictures a second, once in about 13 seconds, because the panel and the camera do not run at quite the same rate. | |
| **5805 MHz is less steady** than the other channels at 50 Mbps: about 30 Mbit/s in our tests. | Use another channel |
| **White balance does nothing.** The Moonlight takes the setting but does not change its picture. | |
| **Race mode** is in the menu, but the Moonlight does not have it. | |

**Fixed in 0.8.1**

- At 720p with 100 pictures a second and 50 Mbps, only half of the pictures were shown, and late.
- *VTX Low Battery* showed up when the VTX was fed by a 5 V supply instead of a battery.
- The automatic change of channel tried the neighbours of a disturbed channel first, which are often disturbed as well.

## What's still untested

- **Flying.** Range, obstacles, movement, interference from other pilots, failsafe.
- Runs longer than a few minutes, and heat.
- 5660 and 5914 MHz, and power levels above 700 mW.
- The goggles' own recorder during a session.
- Installing this repository through the web app. So far it was always built and pushed from a PC.
- Any other VTX than the Moonlight, any other goggles, any other firmware.

## Next steps

1. A steady picture where the air is busy.
2. Shorten the way back to the picture after a lost link by about two seconds.
3. Long runs, heat, and the start with only two antennas.
4. Range and movement, on the ground first.
5. Other Avatar VTXs, with help from people who own them.

Reports help, also of what does not work. Please open an [issue](https://github.com/Rockthecasbahh/open-avatar/issues) with your goggles' firmware, the VTX model, and the session's log (`avatar.log`, called *Avatar* among the logs in the web app). The log contains the numbers of your VTX and goggles; blank them out if you want to keep them private.

## Credits

Open-avatar stands on the work of others.

| Project | What it gave | License |
| --- | --- | --- |
| [tinkerglass-mod-fpvos](https://github.com/bkleiner/tinkerglass-mod-fpvos) by Benedikt Kleiner | **the base of this mod**: programs of our own on the goggles' radio chip, the receiver, the way to the panel | AGPL-3.0-or-later |
| [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) | the platform: installer, menu, display | AGPL-3.0-or-later |
| [toolya](https://toolya.dev) and natartos by grom-labs | what tinkerglass is based on | AGPL-3.0 |
| [tinkerglass-mod-analog](https://github.com/tinkerglass-org/tinkerglass-mod-analog) | the session, the row in Select Aircraft, recording | AGPL-3.0-or-later |
| [tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm) by earlynerd | the row in Select Aircraft, recording, clip handling | AGPL-3.0-or-later |
| [fpvDROID](https://github.com/apoorv1in/fpvDROID) | AR8030 waveform, error correction, video stream and OSD | GPL-2.0-or-later |
| [Open8030](https://github.com/gehee/Open8030) and [fpvOS](https://github.com/gehee/fpvOS) by gehee | protocol documentation, architecture | MIT, GPL-3.0 |
| [CEVA-X SDK for the N3 and G3](https://github.com/E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm) by E420Z | reference and tools for the radio's DSP | AGPL-3.0 |
| [Quicksand](https://github.com/andrew-paglinawan/QuicksandFamily) and [Atkinson Hyperlegible Mono](https://www.brailleinstitute.org/freefont/) | the lettering | SIL OFL 1.1 |

These projects documented how the Avatar link works. Their findings were used as facts, no code was taken:
[Artosyn-Reverse-Engineering](https://github.com/mh1412/Artosyn-Reverse-Engineering) by mh1412 (the Moonlight waveform),
[AVATAR-OPENRF](https://github.com/Fire18Parrot/AVATAR-OPENRF), [AVATAR-SBC-VRX](https://github.com/Fire18Parrot/AVATAR-SBC-VRX) and
[Walksnail-Open](https://github.com/Fire18Parrot/Walksnail-Open) by Fire18Parrot.

The rest comes from recordings of the author's own VRX and VTXs; [docs/protocol.md](docs/protocol.md) writes down what was learned.

## License

Open-avatar, the unofficial open source video receiver for DJI Goggles 3, is free software under the **[GNU Affero General Public License, version 3 or later](LICENSE)** (AGPL-3.0-or-later). You may use, study, share and change it. If you pass on a changed version, or let others use one over a network, you must offer its source under the same license.

This license was not a free choice: the mod builds on AGPL-3.0-or-later code. The notices of the projects it contains are in [NOTICE](NOTICE) and [THIRD-PARTY-NOTICES](THIRD-PARTY-NOTICES). The fonts keep their SIL Open Font License 1.1.

Open-avatar is not affiliated with, authorized or endorsed by DJI, Walksnail, Caddx, Artosyn or Betaflight. Their names are trademarks of their owners and are used only to say what this software works with. It contains no firmware of theirs.
