# Binding a VTX

How to bind a Walksnail Moonlight VTX to open-avatar, the unofficial open source video receiver for DJI Goggles 3. **Each VTX is bound once.** It is saved, and is meant to be recognised by itself from then on.

Two Moonlights were bound this way on air. Those runs used the number of a real Walksnail VRX. Since 0.8.0 each pair of goggles makes up a number of its own; **whether a VTX accepts such a number has not been tried yet.**

## Steps

1. **Power only the VTX you want to bind.** Switch off every other VTX, and the Walksnail VRX.
2. Keep air moving over the VTX.
3. Choose **OPEN AVATAR** in Select Aircraft.
4. Press the joystick, choose **Channel**, then **BIND** at the bottom, and confirm.
5. The screen says *Press the bind button on the VTX*. Press it now, once, not before. The goggles listen for 60 seconds.
6. Wait. The goggles read the VTX's number, and the VTX restarts by itself. With its picture, **Bound** shows for a moment and the menu fades away.

Leave the VTX powered until *Bound*. Back stops a binding; the VTXs saved before stay.

## Changing between saved VTXs

Plug in the one you want to fly. A VTX says its own number in its first answer, and the goggles look it up. *(Tested with recorded answers only, not on air.)*

- Only one VTX at a time. Two that know the goggles both answer and disturb each other.
- A VTX that was bound to other goggles or to a VRX in the meantime has forgotten yours: bind it again.
- The camera settings are kept for each VTX.

The numbers are in `/data/tinkerglass/data/avatar/` on the goggles: `own` (the goggles' number), `bound` (the VTX used last) and `saved` (all of them). They stay when the goggles are switched off. If you delete `own`, the goggles make up a new number and every VTX has to be bound again.

## If it does not work

| What you see | Why | What to do |
| --- | --- | --- |
| *No VTX could be bound* | the button was not pressed, its bind mode was over, or the VTX does not accept the goggles' number | BIND again, and press when the screen asks for it. If it keeps failing, please [report it](../README.md#next-steps) |
| *Two VTXs on: switch one off* | two that know the goggles are powered | power only one |
| *No VTX bound yet*, or *Searching VTX* although yours is on | this VTX is not bound to these goggles (the log says *BIND first*) | bind it |
| A link, but no picture | the VTX's number could not be read, for example because of a weak signal | wait 10 seconds, it asks again; else BIND |
| It stops at *Linking* | the VTX got too hot, or lost power while restarting | let it cool, plug it in, BIND again |

What happened is in the session's log, in the lines that begin with `ml-bind:`.
The radio side of it is described in [protocol.md](protocol.md#pairing).
