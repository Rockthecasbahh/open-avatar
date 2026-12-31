# Recording

Two recorders, one press: the VTX writes its own camera's picture to its card, the goggles write what their panel shows. **Settings > Record Set > REC Device** chooses which: Both (at first), VTX or Goggles.

**The goggles record only without a computer on their USB socket.** While one is connected, DJI's software gives it the goggles' memory card as a drive, and the goggles have none. Open-avatar says so when you start.

- **Takeoff REC** (on by default): arming starts the recording, disarming stops it. In between, a press stops it and the next one starts it again.
- By hand: joystick up, tile **Record**; or **Record** at the bottom of Record Set; or the goggles' own record button.
- A red dot with the time in the status box: it records. The dot appears once the VTX has confirmed.
- A VTX in standby does not record, as with the stock receiver. The goggles do.
- Leaving open-avatar on the ground stops the recording first, so that the file is closed.

## Size and frame rate of the VTX's recording

**VTX REC** offers what your VTX has, frame rate included. Tell the goggles once which one it is: **VTX Model**, in the same page; it is kept with the VTX's number. The goggles cannot read the model from the VTX yet. While it is not known, only 1080P60 and 720P60 are offered: a VTX does not refuse a size it does not have.

| VTX Model | Offered at 60 fps (Standard) | Offered at 100 fps (High) | Tested |
| --- | --- | --- | --- |
| Moonlight | 4KP60, 4KP30, 2.7KP60, 2.7KP30, 1080P60, 720P60 | 1080P100, 1080P60, 720P60 | in work |
| GT, GT2 | 1080P60, 720P60 | 1080P60, 720P60 | no |
| Kit V2, Pro | 1080P60, 720P60 | 1080P60, 720P60 | no |
| Mini 1S | 1080P60, 720P60 | 1080P60, 720P100, 720P60 | no |
| Nano V3 | 1080P60 | 1080P60 | no |

From the makers' pages and manuals. The picture stops for 2 to 4 seconds while the VTX changes its size, so it cannot be changed while armed or while recording. **Built-in EIS** works at 2.7K only.

## Help with other VTXs

If you fly another Avatar VTX: does it record in the sizes above, and does **VTX Card** in Record Set show the free space, and "No SD" without a card? The session's log (`avatar.log`) has lines with `not read`: messages of the VTX nobody has understood yet. One of them may tell the model. Please take out your VTX's number before you send a log.

## What is sent

Message `1c`, command 8 with `1` in front: `01`, width, height (two bytes each, low byte first), frames a second. Command 9 starts, 10 stops, both without data. 21 is the stabilization, 11 the loop, 22 the minutes a file. The VTX tells its state in message `2f`: `01`, then 0 (idle) or 1 (records), then the free space in tenths of a GB (four bytes, low byte first); without a card all of it is 0. Measured on a Walksnail receiver with a Moonlight; [protocol.md](protocol.md) has the frame around it. Code: `include/ml_rec.h`, `include/ml_ctl.h`.
