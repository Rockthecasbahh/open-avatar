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
> - It has only been tried on a bench, with one pair of goggles and two moonlight VTXs. **It has never been flown.** 
> - There is no warranty of any kind. See the [license](LICENSE).

## What's Open-avatar

Open-avatar is an unofficial open source video receiver for DJI Goggles 3. It is a mod for [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) that lets the goggles receive a **Walksnail Avatar VTX with their own radio and antennas**: no Walksnail VRX, no module, no cable.

You pick **OPEN AVATAR** in the goggles' Select Aircraft menu, like any other aircraft. The mod stops DJI's radio, links with your VTX, shows its picture, and talks back to it, so channel, power and camera settings can be changed from the goggles. When you leave, DJI's radio comes back.

![An example of the view in the goggles: a valley with Betaflight's OSD, and under it open-avatar's row with battery, bitrate, latency, VTX status, distance, channel and signal](docs/images/flight.jpg)



**What you need**

| | |
| --- | --- |
| Goggles | DJI Goggles 3 with firmware `01.00.1600`. No other goggles and no other firmware. |
| VTX | Walksnail Avatar VTX |
| Computer | a browser with WebUSB (Chrome, Edge and similar) and a USB cable |

## Latency and bitrate

From the moment the camera takes a picture until the panel shows it, measured on air by the goggles themselves. It has not been checked with an outside camera yet.

| | 1080p, 60 pictures a second | 720p, 100 pictures a second |
| --- | --- | --- |
| **Latency, camera to panel** | **32 ms** (30 to 34) | **34 ms** (29 to 38) |
| **Video bitrate** | **47 Mbps** | **47 Mbps** |
| Pictures shown | all of 60,261 | 99 of 100 |
| Length of the test | 17 minutes | 100 seconds |

Where the 32 ms go: 21 ms for the camera, the VTX and the way through the air, 4 ms in the goggles' video decoder, and 7 ms until the panel's next refresh. The longest that a single picture took in the 17 minutes was 77 ms.

The setting is called 50 Mbps. The Moonlight fills it with 47 Mbps of video; the link itself has room for about 60, by calculation.

## How to install it

Nothing is written to DJI's system partition. tinkerglass lives beside DJI's software and falls back to the stock menu when something fails.

### With tinkerglass's web app

There are two tinkerglass sites that look almost the same. You need the **development site**:

| | [dev.tinkerglass.org/app](https://dev.tinkerglass.org/app/) | tinkerglass.org/app |
| --- | --- | --- |
| How to tell | a yellow bar at the top says *Development build* | no such bar |
| Installs open-avatar | **yes** | no. It has a Developer mode too, but no mods from outside |

The development site puts its own, newer tinkerglass on your goggles. It changes often and may be unstable. Stay with this site afterwards: the normal one has an older version.

In short: **Connect → Update → Developer mode → untrusted mods → choose open-avatar → Install.** Here is each step.

**Before you start**

- On Windows, the goggles' *BULK Interface (Interface 4)* needs the WinUSB driver once: install it with [Zadig](https://zadig.akeo.ie).
- If you tried a mod "until restart" before, restart the goggles.

**1. Connect**

1. Switch the goggles on, wait for their menu, and plug them into the computer.
2. Close every other tab with tinkerglass. Only one can use the goggles' USB connection.
3. Open the development site in Chrome, Edge or a similar browser, click **Connect** and choose the goggles.

**2. Bring tinkerglass up to date.** What you see depends on the goggles:

| The page shows | What to do |
| --- | --- |
| **Update the goggles first** | Click **Update**, then **Review**, then **Install**, and leave the selected mods as they are. Until this is done, the page offers nothing else: no *More*, no *Developer mode*, no ZIP file. |
| A page to install mods, because tinkerglass is not on the goggles yet | Choose the mods you want, then **Review** and **Install** |
| The tabs **Mods**, **Logs** and **More** | Nothing, go on |

It is done when the page says **Mods are running** and has the tabs **Mods**, **Logs** and **More**.

**3. Allow mods from outside**

1. Open the tab **More** and switch on **Developer mode**. A card called *Developer* appears below it.
2. In that card, tick **Show and install untrusted mods**. "Untrusted" means that the tinkerglass project has not reviewed the mod, and that is the case here.

Do not reload the page from here on: the tick would be gone.

**4. Install open-avatar**

1. Open the tab **Mods** and click **Add or remove mods**.
2. Scroll down in the list to **Untrusted** and tick **open-avatar**. Leave the mods you want to keep ticked.
3. Click **Review** at the bottom. It shows what changes. Then click **Install**.
4. Wait for **Mods are running**. Open-avatar is now in the list under **Mods**, with its settings. **OPEN AVATAR** is then in the goggles' Select Aircraft menu, at the end of the list. It can take ten seconds to appear after a start.

**From a file instead of the list:** download `tinkerglass-mod.zip` from the [releases](https://github.com/Rockthecasbahh/open-avatar/releases) and do not unpack it. In step 2, leave open-avatar in the list alone, scroll past the list to **Add Mod from ZIP file**, and choose the file there.

Open-avatar stays on the goggles until you remove it in the same place. To have it after a restart as well, *Start at power-on* has to be on, on the page's overview.

**When something is missing**

| What you see | Why |
| --- | --- |
| No *More* tab | The update from part 2 is not done yet |
| No *Show and install untrusted mods* | You are on the normal site, or Developer mode is off |
| No open-avatar in the list, or no *Add Mod from ZIP file* | The tick is missing. It goes away when the page is reloaded |
| *Update the goggles first*, although it worked last time | The development site has changed since. Do part 2 again; your settings stay |
| *avatar conflicts with fpvos* | This is an older release of open-avatar, which could not be installed beside fpvOS |

**Together with fpvOS**

Open-avatar and the [fpvOS mod](https://github.com/OpenOFDM/tinkerglass-mod-fpvos) can be installed together. With the tick from part 3, fpvOS is at the end of the list under *Add or remove mods*, below *Untrusted*, like open-avatar: tick both before you click **Review**.

Each has its own row in Select Aircraft. Only one of them can use the radio at a time: choosing the other row ends the running session, and choosing it once more starts the new one.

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
| Joystick up | Quick bar: scan, channel, mode, ISO, shutter, white balance, record |
| Press the joystick | Full menu: channels and BIND, settings for camera, display, recording and device, the log |
| Hold Back for 1.5 s, or choose another aircraft | Leaves open-avatar and gives the radio back to DJI |

![Four example screens: the quick bar, the channel page with the Automatic switch and the BIND button, the settings, and the camera settings](docs/images/menus.jpg)


- **Mode.** *Standard* is 1080p at 60 pictures a second and asks for up to 50 Mbps in a 40 MHz wide channel. *High Frame Rate* is 720p at 100 pictures a second and asks for up to 24 Mbps; **Bitrate** in the settings raises that to 50. With a weak signal the rate goes down by itself.
- **FCC mode** is off at first: four channels (5735, 5770, 5805, 5839 MHz) and 25 mW. Switched on, it offers 5660, 5695, 5878 and 5914 MHz too, and more power. Switch it on only where your rules allow it.
- **Betaflight OSD** shows by itself when the flight controller sends one (MSP DisplayPort, HD layout).
- **The row under the picture** shows battery, bitrate, latency, VTX status, distance, channel and signal. *SIGNAL LOST* appears there when the link is gone.
- **Heat.** Open-avatar measures the temperature of the goggles' own radio and warns when it gets hot, and to land when it is critical. It never cuts the signal and never lowers the power for it.

### Automatic channel

**Switch it on or off:** press the joystick, **Channel**, **Automatic**, press, choose *On* or *Off* with up and down, press again. It is on at first. Choosing a channel by hand switches it off.

- **Before the link** the goggles listen to every allowed channel and begin on the best one: little traffic, and room for the full bitrate.
- **During the flight** they judge the link about 140 times a second. They leave a channel when more than 20 of 100 blocks of video are lost for a quarter of a second, or more than 10 of 100 for two seconds, and another channel promises to be better. On the ground 3 of 100 over five seconds are enough.
- **The move:** the goggles tell the VTX inside the running video, and both change at the same moment. In our tests the picture was back after 0.01 to 0.05 seconds. If the VTX did not come along, the goggles go back to it.
- **They stay** when the signal fades or vanishes without any new disturbance, as behind a tree or a wall. Another channel would not help there, and the VTX could not hear the order.
- **After moves that did not help** they wait a few seconds before the next one.

Switch it off when others fly near you on fixed channels.

### Automatic bitrate

**Settings**, **Bitrate** sets the most that is asked for. When the signal gets weak, the goggles ask the VTX for less: from 50 to 33 and 16 Mbps in the same channel. They go back up when the signal allows it.

### Power

**Set it:** press the joystick, **Settings**, **Transmit Power**. The VTX gets the new value as soon as you press, without a question. More than 25 mW needs **FCC Mode**; 1000 and 1200 mW also need an unlocked VTX.

Two things change the power by themselves:

- **Standby Mode** (**Settings**, **Standby Mode**, *On* or *Off*) is a feature of the VTX: low power while the aircraft is disarmed, the power you set once it is armed. The row under the picture then says *Standby Mode, low RF power*. *Off* means full power at once, and more heat on the ground.
- **FCC Mode** *off*: the goggles set the VTX to 25 mW once after linking, never while armed.

Open-avatar does **not** raise or lower the power with the signal's strength. The power you set is the power it flies with.

### Recording

The VTX records its camera on its own card, the goggles record what you see on theirs. **Settings**, **Record Set**, **REC Device** chooses one or both.

- **Arming starts the recording, disarming stops it.** **Takeoff REC** switches that off.
- By hand: joystick up, **Record**, or the goggles' record button. It stops and starts a recording in between, too.
- **VTX REC** sets the resolution and the frame rate together, as the stock receiver does. Tell the goggles once which **VTX Model** you have: they offer only what it can record. A Moonlight goes up to 4K at 60.
- **The goggles record only while no computer is connected to them.** With one connected, DJI's software gives it the goggles' memory card.

Which VTX records what, and how to help with other models: [docs/recording.md](docs/recording.md).

## What was achieved so far, and what was tested

**On air**, on a bench at a few metres and at low power, with one pair of Goggles 3 and two Moonlight VTXs. The longest run took 19 minutes.

| | Result |
| --- | --- |
| Link without a VRX | The goggles call the VTX, link with it, and hold the link in both directions |
| Picture | 1080p60 on the goggles' panel, which runs at 100 Hz, with all four antennas combined |
| Video bitrate | 47 Mbps in the 40 MHz mode on 5839 MHz, up to 46 on 5695, 5735, 5770 and 5878 MHz. 5805 MHz was less steady, about 30 Mbps on average |
| A long run | 17 minutes at 1080p with 47 Mbps: 99.94 of 100 blocks of video read without a fault, the link never lost. The VTX reached 65 °C |
| A run with interference | 19 minutes at 1080p with 46 Mbps: 99.5 of 100 blocks of video read without a fault, the link never lost, 32 ms from camera to panel. The goggles changed the channel by themselves eight times and called off three more changes. The VTX reached 78 °C, the goggles' radio 57 °C |
| Recording in the VTX | started by arming: the Moonlight said that it records after 0.9 s; the stop on disarming was answered within half a second |
| Latency, camera to panel | 32 ms at 1080p, 34 ms at 720p, both at the full rate |
| Change of channel in the running picture | two runs with five changes each: all ten held the link, and the picture was back after 0.02 s or less. In a run between the two, one change went wrong and cost 7 s of picture; that is mended |
| Automatic change of channel | the picture was back after 0.01 to 0.05 s |
| VTX unplugged and plugged in again | *SIGNAL LOST* after 0.6 s; the picture came back at the full rate, 4 s after the VTX was heard again |
| Binding | a second VTX was bound with its button, and the first one bound again without it |
| Saved VTXs | two Moonlights, one after the other, without BIND: each was recognised by itself and showed its picture |
| A made-up number | a Moonlight was bound to a number the goggles had made up, and then to another one |
| Betaflight OSD | a real flight controller's screen showed on the goggles' panel |
| A disturbed channel | with another strong transmitter on or near 5770 MHz and the automatic change of channel off, the picture was **not stable**: 7 to 15 Mbps, with glitches and stutter |
| 100 pictures a second | 720p for 100 seconds with the automatic change of channel on: 47 Mbps, 99 of 100 pictures shown |
| Something in the way for a second | tried nine times by muting the goggles' radio for 1.0 s: six times the picture was back at once, three times the VTX dropped the link and the picture was away for 2.5 to 3.5 s |
| Settings from the goggles | channel, power, picture size, ISO, shutter and saturation were taken by the VTX |

**With the transmitter off**, on the goggles, with recorded or made-up signals: the menu and settings staying responsive at 50 Mbps.

## Known issues

| Issue | What you can do |
| --- | --- |
| **Interference can still cost picture.** A disturbance across four channels once cost 5 seconds. Open-avatar now goes to a channel farther away at once, which took 0.3 seconds in a simulation of the same case. On air it has only met short disturbances so far. | Leave the automatic change of channel on, and keep Wi-Fi routers and other video links away |
| **The picture can stand still a little longer after something was in the way for about a second.** The VTX then sometimes does not hear the goggles any more, although they still see it. Open-avatar looks for it and finds it again: the picture stood still for 0 to 0.3 seconds on top of the obstacle in the latest tests, and the link held. | Keep the VTX in sight of the goggles |
| **The bitrate stays low with a weaker signal or next to a Wi-Fi router.** Open-avatar then asks the VTX for its slowest and safest rate and is careful to go up again: the picture stays whole, with less detail. In a test at 20 MHz next to a router it was 7 to 9 Mbps most of the time, of 23 possible. | Use a channel that has 40 MHz |
| **Only two of the four antennas may work after the start**, which means less range. Seen in 3 of about 45 runs with the transmitter off; the cause is not known. Open-avatar notices it in the first 10 seconds and starts the receiver once more by itself, unless the aircraft is armed. | If the range stays short, leave open-avatar and open it again |
| **Two antennas may stay turned down after strong interference.** Seen once. | Leave open-avatar and open it again |
| **The latency swings between 29 and 38 ms** at 100 pictures a second, once in about 13 seconds, because the panel and the camera do not run at quite the same rate. | |
| **5805 MHz is less steady** than the other channels at 50 Mbps: about 30 Mbps in our tests. | Use another channel |
| **White balance is not settled.** In an earlier measurement the Moonlight took the setting and did not change its picture; in the latest test the picture followed it live. What makes the difference is not known yet. | |
| **No recording in the goggles while a computer is connected to them.** DJI's software gives it the memory card then. | Unplug the USB cable. The VTX records all the same |

## What's still untested

- **Flying.** Range, obstacles, movement, interference from other pilots, failsafe.
- Runs longer than 19 minutes.
- 5660 and 5914 MHz, and power levels above 700 mW.
- Recording in the goggles during a session, and what it costs in heat and smoothness.
- Changing the size of the VTX's recording, and stopping and starting it by hand while armed.
- Standby Mode's change to full power when the aircraft is armed.
- Open-avatar and fpvOS installed together. On a PC the two were checked with fpvOS 0.1.0: installing, the two rows, and handing over the radio.
- Any other VTX than the Moonlight, any other goggles, any other firmware.

## Next steps

1. **Recording:** prove the goggles' own recorder and all sizes of the VTX's, then play them back in the goggles.
2. Hold the link through short obstacles, and use weak signals fully.
3. White balance: find out when the VTX follows it.
4. A steady picture where the air is busy.
5. Range and movement, on the ground first.
6. Other Avatar VTXs, with help from people who own them.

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
